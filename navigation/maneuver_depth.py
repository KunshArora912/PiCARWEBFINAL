# navigation/maneuver_depth.py
import time
import numpy as np
from utils.shared import shared
from hardware.motors import forward, backward, left_rotation, right_rotation, stop_motors

# ---------- Tunables ----------
STOP_CM          = 12.0     # hard stop if center <= this
FRONT_SAFE_CM    = 18.0     # don't advance if center below this
FAR_CLEAR_CM     = 80.0     # consider obstacle passed when center > this (sustained)

BACKUP_SEC       = 0.50
SETTLE_SEC       = 0.16

# Adaptive probe left
PROBE_LEFT_STEP  = 0.16     # one small left step
PROBE_RIGHT_STEP = 0.14     # small right step to correct over-rotate
PROBE_LEFT_MAX   = 0.85     # cap total left probe so we don't face the door

# Wall follow (left-hand rule)
SIDE_TARGET      = 26.0     # desired gap to bottles (left side)
SIDE_TOL         = 8.0      # allowed band

# Nudges and pulses
NUDGE_LEFT_SEC   = 0.10
NUDGE_RIGHT_SEC  = 0.10
GOAL_BIAS_RIGHT  = 0.06     # tiny right bias after forward pulse (keeps heading sane)
FWD_PULSE_SEC    = 0.34
MAX_PULSES       = 22

# Sampling
SAMPLES  = 5
INTERVAL = 0.045
CLEAR_STREAK_N = 3          # need N consecutive frames > FAR_CLEAR_CM

# ---------- Helpers ----------
def _median(vs):
    xs = [v for v in vs if v is not None and np.isfinite(v)]
    return float(np.median(xs)) if xs else float('inf')

def _read_center():
    vals = []
    for _ in range(SAMPLES):
        with shared.obstacle_lock:
            vals.append(shared.obstacle_distance_cm)
        time.sleep(INTERVAL)
    return _median(vals)

def _read_left():
    vals = []
    for _ in range(SAMPLES):
        with shared.obstacle_lock:
            vals.append(shared.obstacle_left_cm)
        time.sleep(INTERVAL)
    return _median(vals)

def _hard_stop():
    """Full stop and clear motion intent so UI controls are required to move again."""
    stop_motors()
    time.sleep(SETTLE_SEC)
    with shared.pose_lock:
        shared.motion = "stop"
        shared.resume_dir = None

def _rotate(side, sec):
    if sec <= 0:
        return
    if side == "left":
        left_rotation()
    else:
        right_rotation()
    time.sleep(sec)
    _hard_stop()

def _fwd(sec):
    if sec <= 0:
        return
    forward()
    time.sleep(sec)
    _hard_stop()

def _safe_nudge(side, sec, before_c):
    """Do a small rotation; if center distance worsens notably, undo it."""
    _rotate(side, sec)
    after_c = _read_center()
    # If we just pointed more into an obstacle, revert a bit
    if after_c + 4.0 < before_c:   # got ~4cm worse
        _rotate("left" if side == "right" else "right", sec * 0.7)
        return False, _read_center()
    return True, after_c

# ---------- Main ----------
def maneuver_depth_only():
    """
    Deterministic left-hand detour with adaptive probe and goal bias:
      - Stop, back up
      - Probe left in small steps until left gap enters target band, w/ cap
      - Pulse forward while keeping left gap ~ target; guard against center worsening
      - After each pulse, apply a tiny right bias to keep global heading sane
      - Exit once center stays > FAR_CLEAR_CM for a few checks
      - Always stop at the end and wait for keyboard control
    """
    if getattr(shared, "maneuver_in_progress", False):
        return {"status": "busy"}

    shared.maneuver_in_progress = True
    try:
        _hard_stop()  # ensure we start parked

        # 0) Back up to make maneuver space
        backward()
        time.sleep(BACKUP_SEC)
        _hard_stop()

        # 1) Adaptive left probe (small increments, capped)
        total_left = 0.0
        for _ in range(10):
            c = _read_center()
            if c <= STOP_CM:
                # too close straight ahead — back a hair and try to unstick
                backward(); time.sleep(0.25); _hard_stop()
            l = _read_left()

            # If already within band, stop probing
            if (SIDE_TARGET - SIDE_TOL) <= l <= (SIDE_TARGET + SIDE_TOL):
                break

            # Decide probe direction: mostly left, but correct if we got too close on left
            if l < (SIDE_TARGET - SIDE_TOL):
                # too close to bottles already → nudge right a little to widen
                ok, _ = _safe_nudge("right", PROBE_RIGHT_STEP, c)
                if ok:
                    total_left = max(0.0, total_left - PROBE_RIGHT_STEP)
                continue

            # else l > upper bound: we need more left to see along the wall
            step = PROBE_LEFT_STEP
            if total_left + step > PROBE_LEFT_MAX:
                # hit cap — stop probing so we don't face the door
                break

            ok, _ = _safe_nudge("left", step, c)
            if ok:
                total_left += step
            # loop continues to re-check band

        # 2) Wall-follow loop with guardrails
        pulses = 0
        clear_streak = 0

        while pulses < MAX_PULSES:
            c_before = _read_center()
            l = _read_left()

            if c_before <= STOP_CM:
                _hard_stop()
                return {"status": "stopped", "message": "Too close during bypass"}

            # Keep left gap near target band
            if l < (SIDE_TARGET - SIDE_TOL):
                # nudge right but revert if it worsens center
                _safe_nudge("right", NUDGE_RIGHT_SEC, c_before)
            elif l > (SIDE_TARGET + SIDE_TOL):
                _safe_nudge("left", NUDGE_LEFT_SEC, c_before)

            # Forward pulse only if center is reasonably safe
            c_gate = _read_center()
            if c_gate <= FRONT_SAFE_CM:
                # too risky to advance; try a tiny right bias to peek
                _safe_nudge("right", NUDGE_RIGHT_SEC * 0.8, c_gate)
                # re-check; if still bad, bail
                if _read_center() <= STOP_CM:
                    _hard_stop()
                    return {"status": "stopped", "message": "Blocked ahead"}
            else:
                _fwd(FWD_PULSE_SEC)
                pulses += 1

                # Tiny right bias to keep heading from drifting left toward the door
                # Skip bias if we’re already too close to left
                l_now = _read_left()
                if l_now > (SIDE_TARGET - 2.0):
                    _safe_nudge("right", GOAL_BIAS_RIGHT, _read_center())

            # Clear-detection: have we passed the front of the bottles?
            c_now = _read_center()
            if c_now > FAR_CLEAR_CM:
                clear_streak += 1
            else:
                clear_streak = 0
            if clear_streak >= CLEAR_STREAK_N:
                break

        # 3) Re-orient approximately toward original heading (small right)
        _rotate("right", max(0.0, min(PROBE_LEFT_MAX, 0.80)) * 0.7)

        # FINAL: park and wait for user input
        _hard_stop()
        return {"status": "success", "message": "Bypassed with adaptive left-wall follow"}

    except Exception as e:
        _hard_stop()
        return {"status": "error", "message": str(e)}
    finally:
        shared.maneuver_in_progress = False
