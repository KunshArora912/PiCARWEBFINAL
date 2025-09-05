# detection/object_detection.py
import time
import numpy as np
from utils.shared import shared, STOP_DISTANCE_CM, WARNING_DISTANCE_CM
from sensors.depth_cam import cam, camera_ok
from hardware.motors import stop_motors

ROI = (0.4, 0.6, 0.45, 0.65)  # fractional center box (x0,x1,y0,y1) for depth sample

def _estimate_front_distance_cm():
    """Average distance in front of robot from depth ROI (returns cm or inf)."""
    if not camera_ok or cam is None: 
        return float("inf")
    frame = cam.requestFrame(5)  # short timeout (ms)
    if frame is None or not hasattr(frame, "depth_data"):
        return float("inf")
    depth = frame.depth_data  # mm ndarray (H,W)
    conf  = frame.confidence_data
    cam.releaseFrame(frame)

    if depth is None or conf is None:
        return float("inf")

    h, w = depth.shape
    x0 = int(ROI[0] * w); x1 = int(ROI[1] * w)
    y0 = int(ROI[2] * h); y1 = int(ROI[3] * h)
    roi = depth[y0:y1, x0:x1]
    roi_conf = conf[y0:y1, x0:x1]
    good = roi_conf > 30
    if not np.any(good):
        return float("inf")
    mm = float(np.median(roi[good]))  # robust to outliers
    if mm <= 0: return float("inf")
    return mm / 10.0  # cm

def start_detection_loop(socketio):
    """Run as a daemon thread from server.py"""
    def _loop():
        last_emit = 0.0
        while True:
            dist_cm = _estimate_front_distance_cm()
            with shared.obstacle_lock:
                shared.obstacle_distance_cm = dist_cm
                shared.obstacle_active = dist_cm < WARNING_DISTANCE_CM

            # Emergency stop at <= 10 cm
            if dist_cm <= STOP_DISTANCE_CM:
                # capture intended direction to resume later
                with shared.pose_lock:
                    if shared.motion != "stop":
                        shared.resume_dir = shared.motion
                stop_motors()
                with shared.pose_lock:
                    shared.motion = "stop"

            # throttle emits to ~10Hz
            now = time.time()
            if now - last_emit >= 0.1:
                socketio.emit('obstacle_update', 
                              {'type': 'obstacle', 'distance': dist_cm})
                last_emit = now
            time.sleep(0.05)
    import threading
    threading.Thread(target=_loop, daemon=True).start()
