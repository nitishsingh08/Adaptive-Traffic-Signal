"""
Camera Diagnostic Script
Tries every index (0-4) with multiple backends to find your DroidCam/phone camera.
"""
import cv2

BACKENDS = [
    ("MSMF  (Media Foundation)", cv2.CAP_MSMF),
    ("DSHOW (DirectShow)",       cv2.CAP_DSHOW),
    ("AUTO  (Let OpenCV decide)", cv2.CAP_ANY),
]

print("=" * 55)
print("  Camera Diagnostic -- scanning indices 0-4...")
print("=" * 55)

found = []

for backend_name, backend in BACKENDS:
    print(f"\n[Backend: {backend_name}]")
    for idx in range(5):
        cap = cv2.VideoCapture(idx, backend)
        if cap.isOpened():
            ret, frame = cap.read()
            w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            status = "[OK] FRAME OK" if ret else "[--] No frame"
            print(f"  Index {idx}: OPENED  [{w}x{h}]  {status}")
            if ret:
                found.append((idx, backend_name, backend, w, h))
        else:
            print(f"  Index {idx}: not available")
        cap.release()

print("\n" + "=" * 55)
if found:
    print(f"  [FOUND]  {len(found)} working source(s):")
    for idx, bname, _, w, h in found:
        print(f"     Index {idx} via {bname.strip()}  [{w}x{h}]")

    # Auto-open the best one
    best_idx, best_name, best_backend, _, _ = found[0]
    print(f"\n  Opening best match: Index {best_idx} via {best_name.strip()} ...")
    cap = cv2.VideoCapture(best_idx, best_backend)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    print("  Press 'q' to quit, 's' to save snapshot.")
    while True:
        ret, frame = cap.read()
        if not ret:
            print("  [WARN] Frame grab failed.")
            break
        cv2.putText(frame, f"Index={best_idx} | {best_name.strip()} | press q to quit",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imshow("Diagnostic Feed", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            cv2.imwrite("diag_snapshot.jpg", frame)
            print("  [INFO] Saved diag_snapshot.jpg")
    cap.release()
    cv2.destroyAllWindows()
else:
    print("  [ERROR]  No working camera found at all!")
    print()
    print("  Checklist:")
    print("  1. Is DroidCam desktop client OPEN and STARTED (clicked Start)?")
    print("  2. Is USB cable plugged in AND phone shows 'File Transfer / MTP'?")
    print("  3. Try: Settings > Developer Options > Revoke USB debugging,")
    print("          reconnect and re-authorize.")
    print("  4. Wi-Fi fallback -- install 'IP Webcam' app on phone, start server,")
    print('     then set CAMERA_SOURCE = "http://<phone-ip>:8080/video"')
print("=" * 55)
