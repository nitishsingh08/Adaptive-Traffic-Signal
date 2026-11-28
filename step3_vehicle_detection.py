"""
STEP 3 — Vehicle Detection & Counting (Classical CV)
=====================================================
Run AFTER step2_roi_selector.py has saved roi_config.json.

Algorithm (classical computer vision):
  1. Capture a "background" frame with no cars.
  2. For each new frame, subtract the background → highlights moving/new objects.
  3. Apply threshold + morphological cleanup → binary mask.
  4. Find contours in each ROI.
  5. Count contours whose area exceeds a minimum threshold (filters noise).
  6. Report car count per road arm.

Key parameters to tune for your matchbox cars (see TUNE section below).
"""

import cv2
import numpy as np
import json
import sys
import time

# ─── TUNE THESE PARAMETERS FOR YOUR SETUP ────────────────────────────────────
CAMERA_SOURCE        = 1        # same as Step 1
ROI_FILE             = "roi_config.json"
MIN_CONTOUR_AREA     = 800      # px² — smaller = more sensitive, bigger = less noise
                                 # Start at 800, lower if cars aren't detected,
                                 # raise if shadows / noise is counted as cars
BLUR_KERNEL          = (21, 21) # Gaussian blur to remove sensor noise
THRESHOLD_VALUE      = 30       # background-diff threshold (0–255)
                                 # Lower = more sensitive (noisy light → raise it)
MORPH_KERNEL_SIZE    = 5        # erosion/dilation kernel for cleaning up mask
BACKGROUND_FRAMES    = 30       # how many frames to average for background model
BG_LEARNING_RATE     = 0.005    # how fast background adapts (0 = static, 0.01 = fast)
                                 # Use 0 for static camera, 0.005 for slight vibration
# ─────────────────────────────────────────────────────────────────────────────

ROI_NAMES  = ["North", "East", "South", "West"]
ROI_COLORS = [(0, 200, 255), (0, 255, 100), (255, 100, 0), (200, 0, 255)]


def load_rois(path):
    try:
        with open(path) as f:
            data = json.load(f)
        rois = {}
        for name in ROI_NAMES:
            if name not in data:
                print(f"[ERROR] ROI '{name}' missing from {path}. Re-run step2.")
                sys.exit(1)
            rois[name] = tuple(data[name])   # (x, y, w, h)
        return rois
    except FileNotFoundError:
        print(f"[ERROR] {path} not found. Run step2_roi_selector.py first.")
        sys.exit(1)


def build_background(cap, n_frames=BACKGROUND_FRAMES):
    """Average n_frames to build a clean background model."""
    print(f"[INFO] Building background model from {n_frames} frames...")
    print("[INFO] Keep the scene EMPTY (no matchbox cars) during this phase!")
    accum = None
    for i in range(n_frames):
        ret, frame = cap.read()
        if not ret:
            print("[ERROR] Camera lost during background building.")
            sys.exit(1)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, BLUR_KERNEL, 0)
        if accum is None:
            accum = np.float32(gray)
        else:
            cv2.accumulateWeighted(gray, accum, 1.0 / n_frames)
        if i % 10 == 0:
            print(f"  Frame {i+1}/{n_frames}")
    print("[INFO] Background ready.")
    return np.uint8(accum)


def count_cars_in_roi(fg_mask, roi):
    """Count distinct car-sized blobs inside one ROI."""
    x, y, w, h = roi
    roi_mask = fg_mask[y:y+h, x:x+w]

    # Morphological clean-up
    kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (MORPH_KERNEL_SIZE, MORPH_KERNEL_SIZE))
    cleaned = cv2.morphologyEx(roi_mask, cv2.MORPH_OPEN,  kernel)
    cleaned = cv2.morphologyEx(cleaned,  cv2.MORPH_CLOSE, kernel)
    cleaned = cv2.dilate(cleaned, kernel, iterations=2)

    contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL,
                                    cv2.CHAIN_APPROX_SIMPLE)
    count = sum(1 for c in contours if cv2.contourArea(c) >= MIN_CONTOUR_AREA)
    return count, cleaned, contours


def draw_debug(frame, rois, counts, contour_data):
    """Draw ROI boxes, car counts, and detected contours."""
    for i, name in enumerate(ROI_NAMES):
        x, y, w, h = rois[name]
        color = ROI_COLORS[i]
        cv2.rectangle(frame, (x, y), (x+w, y+h), color, 2)

        # Road label + count badge
        badge = f"{name}: {counts[name]} car{'s' if counts[name]!=1 else ''}"
        cv2.putText(frame, badge, (x+4, y+22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)

        # Draw contour outlines inside ROI
        raw_contours, cleaned_mask = contour_data[name]
        for c in raw_contours:
            if cv2.contourArea(c) >= MIN_CONTOUR_AREA:
                # Offset contour coords back to full frame space
                c_shifted = c + np.array([[[x, y]]])
                cv2.drawContours(frame, [c_shifted], -1, (0, 0, 255), 2)

    # Summary bar at top
    summary = "  |  ".join([f"{n}: {counts[n]}" for n in ROI_NAMES])
    cv2.putText(frame, summary, (8, frame.shape[0]-12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    cv2.putText(frame, "'b' rebuild bg | 'q' quit",
                (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)
    return frame


def main():
    rois = load_rois(ROI_FILE)

    cap = cv2.VideoCapture(CAMERA_SOURCE)
    if not cap.isOpened():
        print("[ERROR] Cannot open camera.")
        sys.exit(1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    background = build_background(cap)
    bg_float   = np.float32(background)

    print("\n[INFO] Detection running. Place matchbox cars in the road regions.")
    print("       Press 'b' to rebuild background, 'q' to quit.\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            print("[ERROR] Lost camera.")
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, BLUR_KERNEL, 0)

        # Slowly update background to handle lighting drift
        cv2.accumulateWeighted(gray, bg_float, BG_LEARNING_RATE)
        bg_current = np.uint8(bg_float)

        # Absolute difference → foreground mask
        diff = cv2.absdiff(bg_current, gray)
        _, fg_mask = cv2.threshold(diff, THRESHOLD_VALUE, 255, cv2.THRESH_BINARY)

        counts      = {}
        contour_data = {}
        for name in ROI_NAMES:
            cnt, cleaned, contours = count_cars_in_roi(fg_mask, rois[name])
            counts[name]       = cnt
            contour_data[name] = (contours, cleaned)

        # Print counts to console
        count_str = " | ".join([f"{n}={counts[n]}" for n in ROI_NAMES])
        print(f"\r[COUNT] {count_str}   ", end="", flush=True)

        # Draw debug view
        debug_frame = draw_debug(frame.copy(), rois, counts, contour_data)
        cv2.imshow("STEP 3 — Vehicle Detection", debug_frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('b'):
            print("\n[INFO] Rebuilding background...")
            background = build_background(cap)
            bg_float   = np.float32(background)

    cap.release()
    cv2.destroyAllWindows()
    print("\n[INFO] Detection stopped.")


if __name__ == "__main__":
    main()
