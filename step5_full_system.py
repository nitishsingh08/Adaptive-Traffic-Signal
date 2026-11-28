"""
STEP 5 — Full Integrated System (Camera + Detection + ESP32)
=============================================================
Run this for the final demonstration after steps 1–4 all pass.

What it does:
  - Reads camera frames
  - Detects vehicles in each ROI using background subtraction
  - Every SEND_INTERVAL seconds, sends current counts to the ESP32
  - Displays live annotated video feed
  - Shows send status in the corner

Keyboard controls:
  'b' — rebuild background model (use if lighting changes)
  'q' — quit
  's' — take snapshot
"""

import cv2
import numpy as np
import json
import sys
import time
import requests
import threading

# ─── CONFIGURE ───────────────────────────────────────────────────────────────
CAMERA_SOURCE    = 1
ROI_FILE         = "roi_config.json"
ESP32_IP         = "192.168.1.200"   # ← update after flashing ESP32
ESP32_PORT       = 80
SEND_INTERVAL    = 1.5               # seconds between HTTP sends
ESP32_TIMEOUT    = 2

# Detection tuning (same as step3 — adjust to match)
MIN_CONTOUR_AREA = 800
BLUR_KERNEL      = (21, 21)
THRESHOLD_VALUE  = 30
MORPH_KERNEL_SIZE= 5
BG_LEARNING_RATE = 0.005
BACKGROUND_FRAMES= 30
# ─────────────────────────────────────────────────────────────────────────────

ROI_NAMES  = ["North", "East", "South", "West"]
ROI_COLORS = [(0, 200, 255), (0, 255, 100), (255, 100, 0), (200, 0, 255)]
URL        = f"http://{ESP32_IP}:{ESP32_PORT}/counts"

# Shared state (written by detection thread, read by sender thread)
_lock         = threading.Lock()
_counts       = {"North": 0, "East": 0, "South": 0, "West": 0}
_last_status  = "Not sent yet"
_send_ok      = False


def load_rois(path):
    try:
        with open(path) as f:
            data = json.load(f)
        return {name: tuple(data[name]) for name in ROI_NAMES}
    except FileNotFoundError:
        print(f"[ERROR] {path} not found. Run step2_roi_selector.py first.")
        sys.exit(1)


def build_background(cap, n=BACKGROUND_FRAMES):
    print(f"[INFO] Building background ({n} frames). Clear the scene of cars!")
    accum = None
    for i in range(n):
        ret, frame = cap.read()
        if not ret:
            sys.exit(1)
        gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY),
                                 BLUR_KERNEL, 0)
        accum = np.float32(gray) if accum is None else accum
        cv2.accumulateWeighted(gray, accum, 1.0 / n)
    print("[INFO] Background ready.")
    return np.uint8(accum)


def count_cars(fg_mask, roi):
    x, y, w, h = roi
    roi_mask = fg_mask[y:y+h, x:x+w]
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                   (MORPH_KERNEL_SIZE, MORPH_KERNEL_SIZE))
    cleaned = cv2.morphologyEx(roi_mask, cv2.MORPH_OPEN,  k)
    cleaned = cv2.morphologyEx(cleaned,  cv2.MORPH_CLOSE, k)
    cleaned = cv2.dilate(cleaned, k, iterations=2)
    contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL,
                                    cv2.CHAIN_APPROX_SIMPLE)
    valid = [c for c in contours if cv2.contourArea(c) >= MIN_CONTOUR_AREA]
    return len(valid), valid


def sender_thread():
    """Background thread: sends counts to ESP32 every SEND_INTERVAL seconds."""
    global _last_status, _send_ok
    while True:
        time.sleep(SEND_INTERVAL)
        with _lock:
            payload = {k.lower(): v for k, v in _counts.items()}
        try:
            resp = requests.post(URL, json=payload, timeout=ESP32_TIMEOUT)
            ok = resp.status_code == 200
            with _lock:
                _send_ok     = ok
                _last_status = f"HTTP {resp.status_code}: {resp.text.strip()[:30]}"
        except Exception as e:
            with _lock:
                _send_ok     = False
                _last_status = f"Error: {str(e)[:40]}"


def draw_ui(frame, rois, counts, contours_by_roi, status, send_ok):
    overlay = frame.copy()

    for i, name in enumerate(ROI_NAMES):
        x, y, w, h = rois[name]
        color = ROI_COLORS[i]
        cv2.rectangle(overlay, (x, y), (x+w, y+h), color, 2)
        cv2.putText(overlay, f"{name}: {counts[name]}",
                    (x+4, y+22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        for c in contours_by_roi.get(name, []):
            c_shifted = c + np.array([[[x, y]]])
            cv2.drawContours(overlay, [c_shifted], -1, (0, 0, 230), 2)

    # Status panel bottom
    panel_y = frame.shape[0] - 50
    cv2.rectangle(overlay, (0, panel_y), (frame.shape[1], frame.shape[0]),
                  (20, 20, 20), -1)
    send_color = (0, 220, 0) if send_ok else (0, 60, 220)
    cv2.putText(overlay, f"ESP32: {status}", (8, panel_y + 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, send_color, 1)
    summary = "  |  ".join([f"{n}={counts[n]}" for n in ROI_NAMES])
    cv2.putText(overlay, summary, (8, panel_y + 42),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

    cv2.putText(overlay, "b=rebuild bg | q=quit | s=snap",
                (frame.shape[1] - 280, 24), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (180, 180, 180), 1)
    return overlay


def main():
    global _counts, _last_status, _send_ok

    rois = load_rois(ROI_FILE)
    cap  = cv2.VideoCapture(CAMERA_SOURCE)  # auto-backend (CAP_DSHOW fails on this system)
    if not cap.isOpened():
        print("[ERROR] Cannot open camera.")
        sys.exit(1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    background = build_background(cap)
    bg_float   = np.float32(background)

    # Start background sender thread
    t = threading.Thread(target=sender_thread, daemon=True)
    t.start()

    snap_idx = 0
    print("\n[INFO] Full system running. 'b' rebuild bg | 'q' quit | 's' snapshot\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY),
                                 BLUR_KERNEL, 0)
        cv2.accumulateWeighted(gray, bg_float, BG_LEARNING_RATE)
        bg_now = np.uint8(bg_float)

        diff = cv2.absdiff(bg_now, gray)
        _, fg  = cv2.threshold(diff, THRESHOLD_VALUE, 255, cv2.THRESH_BINARY)

        new_counts    = {}
        contours_data = {}
        for name in ROI_NAMES:
            cnt, valid_c = count_cars(fg, rois[name])
            new_counts[name]    = cnt
            contours_data[name] = valid_c

        with _lock:
            _counts.update(new_counts)
            status  = _last_status
            send_ok = _send_ok

        ui = draw_ui(frame, rois, new_counts, contours_data, status, send_ok)
        cv2.imshow("Smart Traffic Light — Full System", ui)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('b'):
            background = build_background(cap)
            bg_float   = np.float32(background)
        elif key == ord('s'):
            fname = f"snap_{snap_idx:03d}.jpg"
            cv2.imwrite(fname, ui)
            print(f"[INFO] Saved {fname}")
            snap_idx += 1

    cap.release()
    cv2.destroyAllWindows()
    print("[INFO] System stopped.")


if __name__ == "__main__":
    main()
