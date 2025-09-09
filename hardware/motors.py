# hardware/motors.py
#
# Safe motor helpers with speed control and soft ramping.
# Uses PWM on the driver "enable" pins and GPIO on direction pins.

import os, time
from gpiozero import DigitalOutputDevice, PWMOutputDevice

# ================== Wiring (BCM) ==================
# Enable / PWM pins (hooked to motor driver's EN / PWM inputs)
ENA = PWMOutputDevice(12, frequency=800, initial_value=0.0)  # was nsleep1
ENB = PWMOutputDevice(13, frequency=800, initial_value=0.0)  # was nsleep2

# Direction pins for the two H-bridges (adjust to your wiring)
AN1 = DigitalOutputDevice(17)
AN2 = DigitalOutputDevice(27)
BN1 = DigitalOutputDevice(22)
BN2 = DigitalOutputDevice(23)

AN3 = DigitalOutputDevice(24)
AN4 = DigitalOutputDevice(25)
BN3 = DigitalOutputDevice(26)
BN4 = DigitalOutputDevice(16)
# ===================================================

# -------- Speeds (0.0 .. 1.0 duty) --------
# You can override these via environment, e.g. MAX_DUTY=0.35
MAX_DUTY        = float(os.getenv("MAX_DUTY", "0.70"))  # cap for straight drive
TURN_DUTY       = float(os.getenv("TURN_DUTY", "0.60"))
BACKUP_DUTY     = float(os.getenv("BACKUP_DUTY", "0.50"))
RAMP_TIME_S     = float(os.getenv("RAMP_TIME", "0.12"))  # seconds to ramp up/down
RAMP_STEPS      = int(os.getenv("RAMP_STEPS", "6"))
IDLE_BRAKE_S    = float(os.getenv("IDLE_BRAKE_S", "0.02"))  # brief hold after stop

# Current commanded duty (for smooth ramps)
_current_duty = 0.0

def set_max_speed(duty: float):
    """Optionally call this from server.py to globally cap speed."""
    global MAX_DUTY
    MAX_DUTY = max(0.0, min(1.0, duty))

def _all_low():
    for pin in (AN1, AN2, BN1, BN2, AN3, AN4, BN3, BN4):
        pin.off()

def setup_gpio():
    """Safe startup: outputs low & PWM off (0% duty)."""
    _all_low()
    ENA.value = 0.0
    ENB.value = 0.0

def _ramp_to(target: float, duration_s: float = RAMP_TIME_S, steps: int = RAMP_STEPS):
    """Smoothly change both enables to target duty."""
    global _current_duty
    target = max(0.0, min(1.0, target))
    start = _current_duty
    if steps <= 1 or duration_s <= 0:
        ENA.value = ENB.value = target
        _current_duty = target
        return
    step = (target - start) / steps
    dt = duration_s / steps
    v = start
    for _ in range(steps):
        v += step
        ENA.value = ENB.value = max(0.0, min(1.0, v))
        time.sleep(dt)
    _current_duty = target

# ---------- Primitive motions (direction + ramp) ----------
def _drive_backward(duty: float):
    # Set direction for both gearboxes to forward
    AN1.on(); AN2.off(); BN1.on(); BN2.off()
    AN3.on(); AN4.off(); BN3.on(); BN4.off()
    _ramp_to(duty)

def _drive_forward(duty: float):
    AN1.off(); AN2.on(); BN1.off(); BN2.on()
    AN3.off(); AN4.on(); BN3.off(); BN4.on()
    _ramp_to(duty)

def _turn_left(duty: float):
    # Left in-place: left wheels backward, right wheels forward (adjust if reversed)
    AN1.off(); AN2.on(); BN1.on(); BN2.off()
    AN3.on();  AN4.off(); BN3.off(); BN4.on()
    _ramp_to(duty)

def _turn_right(duty: float):
    AN1.on();  AN2.off(); BN1.off(); BN2.on()
    AN3.off(); AN4.on();  BN3.on();  BN4.off()
    _ramp_to(duty)

# ---------- Public API (same names as before) ----------
def forward(speed: float | None = None):
    """Move forward with soft start at capped speed."""
    duty = MAX_DUTY if speed is None else min(MAX_DUTY, max(0.0, speed))
    _drive_forward(duty)

def backward(speed: float | None = None):
    duty = BACKUP_DUTY if speed is None else min(BACKUP_DUTY, max(0.0, speed))
    _drive_backward(duty)

def left_rotation(speed: float | None = None):
    duty = TURN_DUTY if speed is None else min(TURN_DUTY, max(0.0, speed))
    _turn_left(duty)

def right_rotation(speed: float | None = None):
    duty = TURN_DUTY if speed is None else min(TURN_DUTY, max(0.0, speed))
    _turn_right(duty)

def stop_motors():
    """Soft stop to zero duty, then coast (or brief brake)."""
    _ramp_to(0.0, duration_s=max(0.1, RAMP_TIME_S * 0.6), steps=max(4, RAMP_STEPS // 2))
    # Optional short brake/hold to settle
    time.sleep(IDLE_BRAKE_S)
    _all_low()
