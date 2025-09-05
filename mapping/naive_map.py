# mapping/naive_map.py
import time, math
import numpy as np
import cv2
import threading
from utils.shared import shared

NAIVE_MAP_SIZE = 1000
NAIVE_RES = 0.02  # m/pixel
CENTER = (NAIVE_MAP_SIZE // 2, NAIVE_MAP_SIZE // 2)
GRID_LOCK = threading.Lock()
GRID = np.ones((NAIVE_MAP_SIZE, NAIVE_MAP_SIZE), dtype=np.uint8) * 127

def _world_to_grid(wx, wy):
    gx = int(CENTER[0] + wx / NAIVE_RES)
    gy = int(CENTER[1] - wy / NAIVE_RES)
    return gx, gy

def _bresenham(x0, y0, x1, y1):
    pts = []
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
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
        ranges = np.array(shared.scan_ranges)
        a0 = shared.scan_angle_min
        da = shared.scan_angle_inc

    with GRID_LOCK:
        GRID = np.ones_like(GRID) * 127
        rx, ry = _world_to_grid(0, 0)

        for i, r in enumerate(ranges):
            if not np.isfinite(r) or r <= 0: continue
            ang = a0 + i * da
            wx = r * math.cos(ang)
            wy = r * math.sin(ang)
            gx, gy = _world_to_grid(wx, wy)
            for x, y in _bresenham(rx, ry, gx, gy):
                if 0 <= x < NAIVE_MAP_SIZE and 0 <= y < NAIVE_MAP_SIZE:
                    GRID[y, x] = 255
            if 0 <= gx < NAIVE_MAP_SIZE and 0 <= gy < NAIVE_MAP_SIZE:
                GRID[gy, gx] = 0
        cv2.circle(GRID, (rx, ry), 5, 64, -1)

def render_naive_map():
    with GRID_LOCK:
        img = cv2.cvtColor(GRID, cv2.COLOR_GRAY2BGR)
        rx, ry = _world_to_grid(0, 0)
        end_x = int(rx + 30 * math.cos(0))
        end_y = int(ry - 30 * math.sin(0))
        cv2.arrowedLine(img, (rx, ry), (end_x, end_y), (0, 0, 255), 2)
        _, jpeg = cv2.imencode('.jpg', img)
        return jpeg.tobytes()

def mapping_loop():
    while True:
        integrate_scan_into_grid()
        with shared.naive_lock:
            shared.naive_jpeg = render_naive_map()
        time.sleep(0.1)
