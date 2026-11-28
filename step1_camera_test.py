"""
STEP 1 — Camera Connection Test (robust version)
=================================================
Tries index 1 (DroidCam) first, then falls back to index 0 (laptop webcam).
Shows a "Waiting..." window immediately so you know it's running.
"""

import cv2
import sys
import time

# ─── CONFIGURE THIS ──────────────────────────────────────────────────────────
# DroidCam via USB is usually index 1 (laptop built-in = index 0)
# For Wi-Fi (IP Webcam app), use: "http://192.168.x.x:8080/video"
CAMERA_SOURCE = 1
TIMEOUT_SEC   = 10   # how long to wait for first frame before giving up
# ─────────────────────────────────────────────────────────────────────────────

def try_open(src):
    """Try to open camera and grab first frame within TIMEOUT_SEC."""
    print(f"[INFO] Opening source: {src}")
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        print(f"[WARN] Could not open index {src}")
        return None

    print(f"[INFO] Source {src} opened. Waiting for first frame...")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    # Show a waiting screen immediately
    import numpy as np
    blank = np.zeros((480, 640, 3), dtype="uint8")
    cv2.putText(blank, f"Connecting to camera {src}...",
                (50, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 255), 2)
    cv2.imshow("STEP 1 - Camera Test", blank)
    cv2.waitKey(1)

    # Try to get a valid frame within timeout
    start = time.time()
    while time.time() - start < TIMEOUT_SEC:
        ret, frame = cap.read()
        if ret and frame is not None and frame.size > 0:
            print(f"[INFO] Got frame from source {src}!")
            return cap
        cv2.waitKey(100)   # keep window responsive

    # Read and discard first 5 frames to clear any driver placeholder buffer
    for _ in range(5):
        cap.read()
    return cap

def main():
    cap = try_open(CAMERA_SOURCE)

    if cap is None:
        print()
        print("[ERROR] Could not get a frame from any camera!")
        print()
        print("  FIX OPTIONS:")
        print("  1. Make sure DroidCam desktop app is open and shows 'Start' was clicked")
        print("  2. Reconnect USB cable and reopen DroidCam")
        print("  3. Install 'IP Webcam' app on phone, start server, then set:")
        print('     CAMERA_SOURCE = "http://<your-phone-ip>:8080/video"')
        cv2.destroyAllWindows()
        sys.exit(1)

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"[INFO] Resolution: {w}x{h}")
    print("[INFO] Live feed active! Press 's' = snapshot  |  'q' = quit")

    snap_idx = 0
    while True:
        ret, frame = cap.read()
        if not ret or frame is None:
            print("[WARN] Frame dropped. Retrying...")
            cv2.waitKey(200)
            continue

        cv2.putText(frame, "Camera OK  |  's' = snapshot  |  'q' = quit",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow("STEP 1 - Camera Test", frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            fname = f"snapshot_{snap_idx:03d}.jpg"
            cv2.imwrite(fname, frame)
            print(f"[INFO] Saved {fname}")
            snap_idx += 1

    cap.release()
    cv2.destroyAllWindows()
    print("[INFO] Camera test done.")

if __name__ == "__main__":
    main()
