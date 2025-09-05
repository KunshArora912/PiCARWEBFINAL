# navigation/object_avoidance.py
import time
from utils.shared import shared, STOP_DISTANCE_CM, WARNING_DISTANCE_CM
from hardware.motors import forward, backward, left_rotation, right_rotation, stop_motors

def wait_until_clear(threshold_cm=25.0, timeout=3.0):
    """Wait up to timeout for front distance to exceed threshold."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        d = shared.obstacle_distance_cm
        if d >= threshold_cm or d == float("inf"):
            return True
        time.sleep(0.05)
    return False

def maneuver_around():
    """Blocking routine to sidestep a front obstacle and end stopped."""
    if shared.maneuver_in_progress:
        return {"status": "busy"}

    shared.maneuver_in_progress = True
    try:
        stop_motors()
        time.sleep(0.3)

        # Step 1: back up a bit to create space
        backward(); time.sleep(0.9); stop_motors(); time.sleep(0.3)

        # Step 2: scan by rotating right in small chunks until path is clearer
        clear = False
        for _ in range(6):  # up to ~270° worth of small rotations if needed
            right_rotation(); time.sleep(0.35); stop_motors(); time.sleep(0.2)
            if wait_until_clear(threshold_cm=30.0, timeout=0.5):
                clear = True
                break

        # Step 3: move forward past obstacle if we found a gap
        if clear:
            forward(); time.sleep(1.4); stop_motors(); time.sleep(0.2)
        else:
            # couldn’t find a gap to the right; try left briefly
            for _ in range(3):
                left_rotation(); time.sleep(0.35); stop_motors(); time.sleep(0.2)
                if wait_until_clear(threshold_cm=30.0, timeout=0.5):
                    forward(); time.sleep(1.2); stop_motors(); time.sleep(0.2)
                    break

        # Step 4: attempt to face original heading again (approximate)
        # (We just rotate back roughly the same that we turned in step 2)
        left_rotation(); time.sleep(0.5); stop_motors()

        # Do NOT auto-resume motion. We just signal we're ready.
        return {"status": "success", "message": "Maneuver completed; ready to continue"}
    except Exception as e:
        stop_motors()
        return {"status": "error", "message": str(e)}
    finally:
        shared.maneuver_in_progress = False
