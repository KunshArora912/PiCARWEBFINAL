# server.py  — threaded, no eventlet, no monkey_patch

from flask import Flask, Response, render_template, request, send_file, jsonify
from flask_socketio import SocketIO
import time, threading, math, numpy as np

# Shared state
from utils.shared import shared

# Depth camera + guard (depth-only)
from sensors.depth_cam import init_depth, start_depth_streamer, get_frame
from detection.depth_guard import start_depth_guard  # emits 'obstacle_update' and updates shared.*

# Mapping + ROS bridge (optional; mapping tolerates missing scans)
from mapping.naive_map import mapping_loop
from ros2_bridge import start_ros_spin_bg

# Motors + maneuver
from hardware.motors import (
    setup_gpio, forward, backward, left_rotation, right_rotation, stop_motors
)
from navigation.maneuver_depth import maneuver_depth_only


# ---------------------------- App / Socket.IO ----------------------------
app = Flask(__name__, static_folder='static', template_folder='templates')
socketio = SocketIO(
    app,
    async_mode='threading',          # keep pure threading
    cors_allowed_origins="*",
    logger=False,
    engineio_logger=False
)


# ------------------------- Background boot sequence ----------------------
init_depth()
start_depth_streamer()                 # depth JPEGs + frames for guard
start_ros_spin_bg()                    # lidar node (ok if topic absent)
threading.Thread(target=mapping_loop, daemon=True).start()
start_depth_guard(socketio)            # depth-only distance + Socket.IO emits


# --------------------------- Simple pose updater -------------------------
def pose_updater():
    """Very simple kinematics for on-page pose; does not affect motors."""
    while True:
        with shared.pose_lock:
            dt = time.time() - shared.last_update
            if dt > 1.0:
                shared.motion = "stop"

            if shared.motion == "forward":
                shared.x += 0.1 * math.cos(shared.th) * dt
                shared.y += 0.1 * math.sin(shared.th) * dt
            elif shared.motion == "backward":
                shared.x -= 0.1 * math.cos(shared.th) * dt
                shared.y -= 0.1 * math.sin(shared.th) * dt
            elif shared.motion == "left":
                shared.th += 0.5 * dt
            elif shared.motion == "right":
                shared.th -= 0.5 * dt

            shared.last_update = time.time()
        time.sleep(0.1)

threading.Thread(target=pose_updater, daemon=True).start()


# -------------------------------- Routes ---------------------------------
@app.route('/')
def index():
    return render_template('index.html')

@app.route('/video_feed')
def video_feed():
    return Response(get_frame(), mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route('/naive_map_feed')
def naive_map_feed():
    def generate():
        while True:
            with shared.naive_lock:
                if shared.naive_jpeg is not None:
                    yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' +
                           shared.naive_jpeg + b'\r\n')
            time.sleep(0.1)
    return Response(generate(), mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route('/reset_naive_map', methods=['POST'])
def reset_naive_map():
    with shared.naive_lock:
        shared.naive_jpeg = None
    return "Map reset", 200

@app.route('/save_naive_map')
def save_naive_map():
    with shared.naive_lock:
        if shared.naive_jpeg is not None:
            return Response(shared.naive_jpeg, mimetype='image/jpeg')
    return "No map data available", 404

@app.route('/move', methods=['POST'])
def move():
    direction = request.form.get('direction', 'stop')

    # Safety: block forward if obstacle active
    with shared.obstacle_lock:
        if shared.obstacle_active and direction == 'forward':
            direction = 'stop'

    with shared.pose_lock:
        if direction != "stop":
            shared.resume_dir = direction
        shared.motion = direction
        shared.last_update = time.time()

    if direction == 'forward':
        forward()
    elif direction == 'backward':
        backward()
    elif direction == 'left':
        left_rotation()
    elif direction == 'right':
        right_rotation()
    else:
        stop_motors()

    return 'OK', 200

@app.route('/maneuver_depth', methods=['POST'])
def do_maneuver_depth():
    """Depth-only bypass routine triggered by the UI."""
    stop_motors()
    result = maneuver_depth_only()  # returns dict with status/message
    return jsonify(result), (200 if result.get("status") == "success" else 500)

@app.route('/debug_distance')
def debug_distance():
    """Lightweight JSON so the UI can poll when Socket.IO is quiet."""
    with shared.obstacle_lock:
        d = shared.obstacle_distance_cm
        active = shared.obstacle_active
    d_out = float(d) if (d is not None and np.isfinite(d)) else None
    return jsonify({"distance_cm": d_out, "active": bool(active)})

@app.route('/favicon.ico')
def favicon():
    return send_file('static/favicon.ico')


# --------------------------- Socket.IO events ----------------------------
@socketio.on('connect')
def on_connect():
    print('[WS] Client connected')
    socketio.emit('obstacle_update', {'type': 'obstacle', 'distance': float('inf')})

@socketio.on('disconnect')
def on_disconnect():
    print('[WS] Client disconnected')


# --------------------------------- Main ----------------------------------
if __name__ == '__main__':
    setup_gpio()
    # allow_unsafe_werkzeug avoids Socket.IO dev-server nag
    socketio.run(app, host='0.0.0.0', port=5000, debug=False, allow_unsafe_werkzeug=True)
