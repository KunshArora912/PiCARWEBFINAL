# sensors/depth_cam.py
import os, time, threading
import numpy as np
import cv2

# ---------- Optional Depth camera ----------
DISABLE_DEPTH = os.getenv("DISABLE_DEPTH", "0") == "1"
try:
    import ArducamDepthCamera as ac
except Exception:
    ac = None
    DISABLE_DEPTH = True

# Public flags/handles
camera_ok = False
cam = None

# Range & thresholds
MAX_DISTANCE = int(os.getenv("DEPTH_MAX_MM", "4000"))  # mm (Arducam control RANGE)
CONFIDENCE_MIN_VIS = int(os.getenv("DEPTH_CONF_MIN_VIS", "30"))  # for masking the preview

# Latest frames (updated by background thread)
_latest_color_bgr = None       # color-mapped depth (BGR)
_latest_depth_mm  = None       # raw depth (mm), HxW uint16
_latest_conf      = None       # confidence (0..255), HxW uint8
_latest_jpeg      = None       # JPEG bytes for /video_feed

_lock = threading.Lock()
_running = False


def init_depth():
    """Initialize Arducam depth camera and start the producer (non-fatal if missing)."""
    global cam, camera_ok
    if DISABLE_DEPTH or ac is None:
        camera_ok = False
        print("[INFO] Depth disabled by env or module missing.")
        return
    try:
        c = ac.ArducamCamera()
        c.open(ac.Connection.CSI, 0)  # CAM0; try 1 for CAM1 if needed
        c.start(ac.FrameType.DEPTH)
        c.setControl(ac.Control.RANGE, MAX_DISTANCE)
        _ = c.getControl(ac.Control.RANGE)
        cam = c
        camera_ok = True
        print(f"[INFO] Depth camera initialized (range={MAX_DISTANCE}).")
        start_depth_streamer()
    except Exception as e:
        print(f"[WARN] Depth camera init failed: {e}")
        camera_ok = False
        cam = None


def _producer_loop():
    """Continuously grab frames, cache raw arrays, and build a JPEG preview."""
    global _latest_color_bgr, _latest_depth_mm, _latest_conf, _latest_jpeg
    while _running:
        if not camera_ok or cam is None:
            time.sleep(0.2)
            continue
        try:
            frame = cam.requestFrame(1500)
            if frame is None or not isinstance(frame, ac.DepthData):
                time.sleep(0.01)
                continue

            # COPY data BEFORE releasing the frame
            depth_mm = frame.depth_data.copy()          # HxW uint16 in millimeters
            conf     = frame.confidence_data.copy()     # HxW uint8 (0..255)
            cam.releaseFrame(frame)

            # Build a colored preview image
            # Scale mm -> [0..255], then apply COLORMAP_RAINBOW
            # Guard against division by zero
            scale = 255.0 / float(MAX_DISTANCE if MAX_DISTANCE > 0 else 1)
            img_u8 = (depth_mm * scale).clip(0, 255).astype(np.uint8)
            color  = cv2.applyColorMap(img_u8, cv2.COLORMAP_RAINBOW)

            # Mask low-confidence regions in preview only (debug convenience)
            if conf is not None:
                color[conf < CONFIDENCE_MIN_VIS] = (0, 0, 0)

            ok, jpeg = cv2.imencode('.jpg', color, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
            if not ok:
                time.sleep(0.01)
                continue

            with _lock:
                _latest_depth_mm  = depth_mm
                _latest_conf      = conf
                _latest_color_bgr = color
                _latest_jpeg      = jpeg.tobytes()

        except Exception:
            # Keep running even if one frame fails
            time.sleep(0.02)


def start_depth_streamer():
    """Start background depth producer so both /video_feed and detection can read."""
    global _running
    if _running:
        return
    _running = True
    t = threading.Thread(target=_producer_loop, daemon=True)
    t.start()


# --------------- Public getters used by other modules ----------------

def get_latest_color_bgr():
    """Returns a COPY of the latest BGR preview image (or None)."""
    with _lock:
        return None if _latest_color_bgr is None else _latest_color_bgr.copy()

def get_latest_depth_mm():
    """
    Returns (depth_mm, confidence) where:
      - depth_mm: HxW uint16 array in millimeters
      - confidence: HxW uint8 array (0..255)
    Returns (None, None) if not ready.
    """
    with _lock:
        d = None if _latest_depth_mm is None else _latest_depth_mm.copy()
        c = None if _latest_conf     is None else _latest_conf.copy()
        return d, c

def get_frame():
    """Yield latest JPEGs for the HTTP MJPEG stream (/video_feed)."""
    blank = np.zeros((240, 320, 3), dtype=np.uint8)
    cv2.putText(blank, "No depth / permission", (12, 120),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)

    while True:
        with _lock:
            jpeg = _latest_jpeg
        if jpeg is not None:
            yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpeg + b'\r\n')
        else:
            ok, jpg = cv2.imencode('.jpg', blank)
            if ok:
                yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg.tobytes() + b'\r\n')
        time.sleep(0.05)  # ~20 FPS cap
