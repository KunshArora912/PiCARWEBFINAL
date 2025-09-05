# sensors/depth_cam.py
import os, time, glob, stat
import numpy as np
import cv2

DISABLE_DEPTH = os.getenv("DISABLE_DEPTH", "0") == "1"

try:
    import ArducamDepthCamera as ac
except Exception:
    ac = None
    DISABLE_DEPTH = True

MAX_DISTANCE = 4000  # mm from SDK
CONFIDENCE_THRESH = 30

cam = None
camera_ok = False
_range = MAX_DISTANCE

def init_depth():
    global cam, camera_ok, _range
    if DISABLE_DEPTH or ac is None:
        camera_ok = False
        print("[INFO] Depth disabled by env or module missing.")
        return
    last_err = None
    for dev in sorted(glob.glob("/dev/i2c-*")):
        try:
            st = os.stat(dev)
            print(f"[DEBUG] Trying {dev} (mode={stat.filemode(st.st_mode)})")
            c = ac.ArducamCamera()
            c.open(ac.Connection.CSI, 0)  # CAM0
            c.start(ac.FrameType.DEPTH)
            c.setControl(ac.Control.RANGE, MAX_DISTANCE)
            _range = c.getControl(ac.Control.RANGE)
            cam = c
            camera_ok = True
            print(f"[INFO] Depth camera initialized (range={_range}).")
            return
        except Exception as e:
            last_err = e
            print(f"[WARN] {dev} didn’t work: {e}")
    print(f"[WARN] Depth camera init failed: {last_err}")
    cam = None
    camera_ok = False

def get_frame():
    """Generator of MJPEG bytes from depth or a placeholder when disabled."""
    if not camera_ok or cam is None:
        blank = np.zeros((240, 320, 3), dtype=np.uint8)
        cv2.putText(blank, "Depth disabled / no permission", (12, 120),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)
        while True:
            ok, jpeg = cv2.imencode('.jpg', blank)
            if ok:
                yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' +
                       jpeg.tobytes() + b'\r\n')
            time.sleep(0.3)
    else:
        while True:
            frame = cam.requestFrame(2000)
            if frame is None or not hasattr(frame, "depth_data"):
                time.sleep(0.02)
                continue
            depth_buf = frame.depth_data  # mm
            conf_buf  = frame.confidence_data
            img = (depth_buf * (255.0 / max(1, _range))).astype(np.uint8)
            img = cv2.applyColorMap(img, cv2.COLORMAP_RAINBOW)
            img[conf_buf < CONFIDENCE_THRESH] = (0, 0, 0)
            ok, jpeg = cv2.imencode('.jpg', img)
            if ok:
                yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' +
                       jpeg.tobytes() + b'\r\n')
            cam.releaseFrame(frame)
