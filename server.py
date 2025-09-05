# server.py
from flask import Flask, Response, render_template, request, send_file, jsonify
from flask_socketio import SocketIO
import time, threading, math, numpy as np

from utils.shared import shared
from sensors.depth_cam import init_depth, get_frame
from hardware.motors import setup_gpio, forward, backward, left_rotation, right_rotation, stop_motors
from ros2_bridge import start_ros_spin_bg
from mapping.naive_map import mapping_loop
from detection.object_detection import start_detection_loop
from navigation.object_avoidance import maneuver_around

app = Flask(__name__)
socketio = SocketIO(app, async_mode='threading')

# ---------- Background: ROS + depth + detection + mapping ----------
init_depth()
start_ros_spin_bg()
threading.Thread(target=mapping_loop, daemon=True).start()
start_detection_loop(socketio)

# ---------- Simple kinematic pose updater (unchanged behavior) ----------
def pose_updater():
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

# ----------------------------- Routes -----------------------------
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
    # mapping module regenerates from latest scan; here we just clear the stream buffer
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

    # Block forward movement if obstacle is active (front)
    with shared.obstacle_lock:
        if shared.obstacle_active and direction == 'forward':
            direction = 'stop'

    with shared.pose_lock:
        if direction != "stop":
            shared.resume_dir = direction  # remember where user wanted to go
        shared.motion = direction
        shared.last_update = time.time()

    if direction == 'forward':   forward()
    elif direction == 'backward': backward()
    elif direction == 'left':     left_rotation()
    elif direction == 'right':    right_rotation()
    else:                         stop_motors()

    return 'OK', 200

@app.route('/maneuver_around', methods=['POST'])
def do_maneuver():
    stop_motors()  # ensure we start from a halt
    result = maneuver_around()
    return jsonify(result), (200 if result.get("status") == "success" else 500)

@app.route('/favicon.ico')
def favicon():
    return send_file('static/favicon.ico')

# Socket.IO events (optional logs)
@socketio.on('connect')
def on_connect():
    print('[WS] Client connected')

@socketio.on('disconnect')
def on_disconnect():
    print('[WS] Client disconnected')

if __name__ == '__main__':
    setup_gpio()
    socketio.run(app, host='0.0.0.0', port=5000, debug=False)
