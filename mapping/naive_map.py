# mapping/naive_map.py
import time, math, numpy as np, cv2, threading
from utils.shared import shared

# ---- Tunables ---------------------------------------------------
NAIVE_MAP_SIZE   = 1600       # internal grid size (keep large for detail)
NAIVE_RES        = 0.008      # meters per pixel (was 0.02); smaller = more zoom
UPSCALE_FACTOR   = 2          # render scale for crisp display
VIEW_RADIUS_M    = 5.0        # crop +/- this many meters around the robot
ARROW_PIX        = 60         # robot heading arrow length (in px in the grid)
# ----------------------------------------------------------------

CENTER   = (NAIVE_MAP_SIZE // 2, NAIVE_MAP_SIZE // 2)
GRID_LOCK = threading.Lock()
GRID     = np.ones((NAIVE_MAP_SIZE, NAIVE_MAP_SIZE), dtype=np.uint8) * 127

def _world_to_grid(wx, wy):
    gx = int(CENTER[0] + wx / NAIVE_RES)
    gy = int(CENTER[1] - wy / NAIVE_RES)
    return gx, gy

def _bresenham(x0, y0, x1, y1):
    pts = []
    dx = abs(x1 - x0); dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1; sy = 1 if y0 < y1 else -1
    err = dx + dy
    while True:
        pts.append((x0, y0))
        if x0 == x1 and y0 == y1: break
        e2 = 2 * err
        if e2 >= dy:
            if x0 == x1: break
            err += dy; x0 += sx
        if e2 <= dx:
            if y0 == y1: break
            err += dx; y0 += sy
    return pts

def integrate_scan_into_grid():
    global GRID
    with shared.scan_lock:
        if shared.scan_ranges is None: return
        ranges = np.array(shared.scan_ranges, dtype=float)
        a0 = shared.scan_angle_min; da = shared.scan_angle_inc

    with GRID_LOCK:
        GRID[:] = 127
        rx, ry = _world_to_grid(0, 0)
        for i, r in enumerate(ranges):
            if not np.isfinite(r) or r <= 0: 
                continue
            ang = a0 + i*da
            wx = r * math.cos(ang); wy = r * math.sin(ang)
            gx, gy = _world_to_grid(wx, wy)
            # free space
            for x, y in _bresenham(rx, ry, gx, gy):
                if 0 <= x < NAIVE_MAP_SIZE and 0 <= y < NAIVE_MAP_SIZE:
                    GRID[y, x] = 255
            # obstacle cell
            if 0 <= gx < NAIVE_MAP_SIZE and 0 <= gy < NAIVE_MAP_SIZE:
                GRID[gy, gx] = 0
        # robot marker
        cv2.circle(GRID, (rx, ry), 6, 64, -1)

def _crop_around_robot(img_bgr, rx, ry):
    """Crop a square window of +/- VIEW_RADIUS_M around the robot."""
    half_px = int(VIEW_RADIUS_M / NAIVE_RES)
    x0 = max(0, rx - half_px);   y0 = max(0, ry - half_px)
    x1 = min(img_bgr.shape[1], rx + half_px); y1 = min(img_bgr.shape[0], ry + half_px)

    crop = img_bgr[y0:y1, x0:x1].copy()

    # Draw robot and heading inside the crop
    cx = rx - x0; cy = ry - y0
    cv2.circle(crop, (cx, cy), 6, (64, 64, 64), -1)
    ex = int(cx + ARROW_PIX * math.cos(0))
    ey = int(cy - ARROW_PIX * math.sin(0))
    cv2.arrowedLine(crop, (cx, cy), (ex, ey), (0, 0, 255), 2, tipLength=0.25)
    return crop

def render_naive_map():
    with GRID_LOCK:
        img = cv2.cvtColor(GRID, cv2.COLOR_GRAY2BGR)
        rx, ry = _world_to_grid(0, 0)

        # Crop to zoom around the robot
        img = _crop_around_robot(img, rx, ry)

        # Upscale for a sharper display in the browser
        if UPSCALE_FACTOR > 1:
            img = cv2.resize(
                img, None, fx=UPSCALE_FACTOR, fy=UPSCALE_FACTOR,
                interpolation=cv2.INTER_NEAREST
            )

        _, jpeg = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        return jpeg.tobytes()

def mapping_loop():
    while True:
        integrate_scan_into_grid()
        with shared.naive_lock:
            shared.naive_jpeg = render_naive_map()
        time.sleep(0.1)
