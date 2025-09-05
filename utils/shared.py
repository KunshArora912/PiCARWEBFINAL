# utils/shared.py
import threading, time
from dataclasses import dataclass, field

# Distances in centimeters
WARNING_DISTANCE_CM = 50
STOP_DISTANCE_CM    = 10

@dataclass
class Shared:
    # Lidar scan
    scan_lock: threading.Lock = field(default_factory=threading.Lock)
    scan_ranges: list | None = None
    scan_angle_min: float = 0.0
    scan_angle_inc: float = 0.0
    scan_stamp: float = 0.0

    # Pose & motion intent (for your simple kinematics)
    pose_lock: threading.Lock = field(default_factory=threading.Lock)
    x: float = 0.0
    y: float = 0.0
    th: float = 0.0
    motion: str = "stop"     # "forward","backward","left","right","stop"
    last_update: float = time.time()
    resume_dir: str | None = None  # last safe intended direction (e.g., "forward")

    # Map streaming
    naive_lock: threading.Lock = field(default_factory=threading.Lock)
    naive_jpeg: bytes | None = None

    # Obstacle state
    obstacle_lock: threading.Lock = field(default_factory=threading.Lock)
    obstacle_distance_cm: float = float("inf")
    obstacle_active: bool = False
    maneuver_in_progress: bool = False

shared = Shared()
