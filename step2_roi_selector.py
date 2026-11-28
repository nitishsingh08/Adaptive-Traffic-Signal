"""
STEP 2 — ROI (Region of Interest) Selector
============================================
Run this AFTER step1_camera_test.py succeeds.

Purpose:
  This tool lets you draw 4 rectangular ROIs on the live camera image —
  one for each road arm of your intersection. The ROI coordinates are
  saved to 'roi_config.json' and used by the vehicle counter.

How to use:
  1. Place your matchbox-car intersection board under the camera.
  2. Run this script. You will see the live feed.
  3. Click and drag to draw each road region (North, East, South, West).
  4. Press 's' to save after drawing all 4 boxes.
  5. Press 'r' to reset and redraw if you make a mistake.
  6. Press 'q' to quit without saving.

The saved JSON looks like:
  {
    "North": [x, y, w, h],
    "East":  [x, y, w, h],
    "South": [x, y, w, h],
    "West":  [x, y, w, h]
  }
"""

import cv2
import json
import numpy as np

# ─── MUST MATCH step1_camera_test.py ─────────────────────────────────────────
CAMERA_SOURCE = 1      # change to match what worked in Step 1
ROI_FILE      = "roi_config.json"
ROI_NAMES     = ["North", "East", "South", "West"]
ROI_COLORS    = [(0, 200, 255), (0, 255, 100), (255, 100, 0), (200, 0, 255)]
# ─────────────────────────────────────────────────────────────────────────────

rois      = []       # list of (x, y, w, h)
drawing   = False
start_pt  = (0, 0)
live_rect = None     # rectangle being drawn right now
frame_ref = None     # snapshot for drawing preview


def mouse_cb(event, x, y, flags, param):
    global drawing, start_pt, live_rect
    if len(rois) >= len(ROI_NAMES):
        return
    if event == cv2.EVENT_LBUTTONDOWN:
        drawing  = True
        start_pt = (x, y)
    elif event == cv2.EVENT_MOUSEMOVE and drawing:
        live_rect = (start_pt[0], start_pt[1],
                     x - start_pt[0], y - start_pt[1])
    elif event == cv2.EVENT_LBUTTONUP:
        drawing = False
        rx = min(start_pt[0], x)
        ry = min(start_pt[1], y)
        rw = abs(x - start_pt[0])
        rh = abs(y - start_pt[1])
        if rw > 10 and rh > 10:
            rois.append((rx, ry, rw, rh))
            live_rect = None
            print(f"[INFO] ROI {ROI_NAMES[len(rois)-1]} drawn: x={rx} y={ry} w={rw} h={rh}")


def draw_overlays(base_frame):
    display = base_frame.copy()
    for i, (x, y, w, h) in enumerate(rois):
        cv2.rectangle(display, (x, y), (x+w, y+h), ROI_COLORS[i], 2)
        cv2.putText(display, ROI_NAMES[i], (x+4, y+20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, ROI_COLORS[i], 2)
    if live_rect:
        rx, ry, rw, rh = live_rect
        if rw > 0 and rh > 0:
            idx = len(rois)
            cv2.rectangle(display, (rx, ry), (rx+rw, ry+rh), ROI_COLORS[idx], 1)

    # Status bar
    remaining = ROI_NAMES[len(rois):]  if len(rois) < len(ROI_NAMES) else []
    status = f"Next: {remaining[0] if remaining else 'ALL DONE'}  |  's' save  'r' reset  'q' quit"
    cv2.putText(display, status, (8, display.shape[0]-10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,255,255), 2)
    return display


def main():
    global frame_ref
    cap = cv2.VideoCapture(CAMERA_SOURCE)
    if not cap.isOpened():
        print("[ERROR] Cannot open camera. Fix CAMERA_SOURCE first.")
        return

    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    cv2.namedWindow("STEP 2 — Draw ROIs")
    cv2.setMouseCallback("STEP 2 — Draw ROIs", mouse_cb)

    print("[INFO] Draw 4 road regions in order: North → East → South → West")

    while True:
        ret, frame = cap.read()
        if not ret:
            print("[ERROR] Lost camera feed.")
            break
        frame_ref = frame

        display = draw_overlays(frame)
        cv2.imshow("STEP 2 — Draw ROIs", display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('r'):
            rois.clear()
            print("[INFO] ROIs reset. Draw again from North.")
        elif key == ord('s'):
            if len(rois) < len(ROI_NAMES):
                print(f"[WARN] Only {len(rois)} ROIs drawn. Need {len(ROI_NAMES)}.")
            else:
                config = {ROI_NAMES[i]: list(rois[i]) for i in range(len(ROI_NAMES))}
                with open(ROI_FILE, "w") as f:
                    json.dump(config, f, indent=2)
                print(f"[INFO] ROIs saved to {ROI_FILE}")
                print(json.dumps(config, indent=2))

    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
