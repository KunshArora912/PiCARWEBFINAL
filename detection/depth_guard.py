# detection/depth_guard.py
import time, threading, numpy as np
from sensors.depth_cam import get_latest_depth_mm, start_depth_streamer
from utils.shared import shared

# ---------------- Tunables ----------------
# ROIs (fractions of width/height). Focus near the bottom (what you’ll hit first)
ROI_CENTER = (0.44, 0.56, 0.60, 0.92)  # x0,x1,y0,y1
ROI_LEFT   = (0.26, 0.40, 0.58, 0.92)
ROI_RIGHT  = (0.60, 0.74, 0.58, 0.92)

MIN_CONF   = 30         # ignore pixels with conf < MIN_CONF
PERCENTILE = 25         # robust distance in ROI (cm at this percentile)
EMA_ALPHA  = 0.45       # smoothing

# Stop/warn hysteresis
STOP_ON_CM  = 12.0
STOP_OFF_CM = 18.0
WARN_ON_CM  = 40.0
WARN_OFF_CM = 48.0

CLEAR_CONSEC = 4        # frames > STOP_OFF to clear stop latch

EMIT_HZ = 10
# ------------------------------------------

_running = False
_thread  = None

# EMA state
_c_ema = _l_ema = _r_ema = None

def _roi_slice(shape, roi):
    h, w = shape[:2]
    x0 = int(roi[0]*w); x1 = int(roi[1]*w)
    y0 = int(roi[2]*h); y1 = int(roi[3]*h)
    return slice(y0, y1), slice(x0, x1)

def _robust_cm(depth_mm, conf, roi):
    ys, xs = _roi_slice(depth_mm.shape, roi)
    dm = depth_mm[ys, xs].astype(np.float32)
    if conf is not None:
        cf = conf[ys, xs]
        valid = (dm > 0) & np.isfinite(dm) & (cf >= MIN_CONF)
    else:
        valid = (dm > 0) & np.isfinite(dm)

    if not np.any(valid):
        return float('inf')

    cm = float(np.percentile(dm[valid], PERCENTILE)) / 10.0
    # clip to reasonable range
    return max(4.0, min(300.0, cm))

def _ema(prev, curr, a):
    return curr if prev is None else (a*curr + (1.0-a)*prev)

def start_depth_guard(socketio):
    """Start the background detector and stream emitter."""
    global _running, _thread
    if _running:
        return
    start_depth_streamer()
    _running = True
    _thread  = threading.Thread(target=_loop, args=(socketio,), daemon=True)
    _thread.start()

def _loop(socketio):
    global _c_ema, _l_ema, _r_ema
    last_emit = 0.0

    stop_latch = False
    stop_clear_streak = 0

    while _running:
        depth_mm, conf = get_latest_depth_mm()
        if depth_mm is None:
            time.sleep(0.05)
            continue

        c_cm = _robust_cm(depth_mm, conf, ROI_CENTER)
        l_cm = _robust_cm(depth_mm, conf, ROI_LEFT)
        r_cm = _robust_cm(depth_mm, conf, ROI_RIGHT)

        # EMA smoothing
        _c_ema = _ema(_c_ema, c_cm, EMA_ALPHA)
        _l_ema = _ema(_l_ema, l_cm, EMA_ALPHA)
        _r_ema = _ema(_r_ema, r_cm, EMA_ALPHA)

        c = float(_c_ema); l = float(_l_ema); r = float(_r_ema)

        # ----- STOP/WARN hysteresis on center only -----
        if not stop_latch:
            if c <= STOP_ON_CM:
                stop_latch = True
                stop_clear_streak = 0
        else:
            if c >= STOP_OFF_CM:
                stop_clear_streak += 1
                if stop_clear_streak >= CLEAR_CONSEC:
                    stop_latch = False
                    stop_clear_streak = 0
            else:
                stop_clear_streak = 0

        warn_flag = (c <= WARN_ON_CM) if not stop_latch else True
        if not warn_flag and c < WARN_OFF_CM:
            warn_flag = True  # keep warn until c >= WARN_OFF_CM

        # Publish to shared
        with shared.obstacle_lock:
            shared.obstacle_distance_cm = c
            shared.obstacle_left_cm  = l
            shared.obstacle_right_cm = r
            shared.obstacle_active   = stop_latch

        # Emergency brake if needed
        if stop_latch and c <= STOP_ON_CM:
            try:
                from hardware.motors import stop_motors
                stop_motors()
                with shared.pose_lock:
                    shared.motion = "stop"
            except Exception:
                pass

        # Emit to UI at EMIT_HZ
        now = time.time()
        if now - last_emit >= 1.0 / EMIT_HZ:
            try:
                socketio.emit('obstacle_update', {
                    'type': 'obstacle',
                    'distance': float(min(c, 9999.0)),
                    'warn': bool(warn_flag),
                    'stop': bool(stop_latch),
                })
            except Exception:
                pass
            last_emit = now

        time.sleep(0.02)  # ~50 Hz loop
