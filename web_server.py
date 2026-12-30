"""
Flask Web Server for Drone Tracking System GCS (Ground Control Station).
Provides MJPEG live video streaming, telemetry APIs, ROI selection endpoint,
flight control commands, and read-only PID config display.
"""

import time
import json
import logging
import threading
import cv2
from flask import Flask, render_template, Response, request, jsonify
from flask_cors import CORS

import config

# Suppress verbose Flask logging
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

app = Flask(__name__, template_folder='templates', static_folder='static')
CORS(app)

# Global references set by main.py
latest_frame = None
latest_telemetry = {}
tracker_instance = None
mavlink_instance = None
frame_lock = threading.Lock()


def update_web_state(frame, telemetry_dict, tracker_ref, mavlink_ref):
    """
    Called by main.py every loop iteration to push the latest processed frame
    and telemetry metrics to the web server.
    """
    global latest_frame, latest_telemetry, tracker_instance, mavlink_instance
    with frame_lock:
        if frame is not None:
            latest_frame = frame.copy()
        latest_telemetry = telemetry_dict
        tracker_instance = tracker_ref
        mavlink_instance = mavlink_ref


def generate_mjpeg():
    """
    Generator function for streaming live JPEG frames to the browser.
    """
    while True:
        with frame_lock:
            if latest_frame is None:
                time.sleep(0.03)
                continue
            
            # Encode frame as JPEG
            ret, buffer = cv2.imencode('.jpg', latest_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if not ret:
                time.sleep(0.03)
                continue
            
            frame_bytes = buffer.tobytes()

        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
        time.sleep(0.03)


@app.route('/')
def index():
    """Renders the main Ground Control Station web dashboard."""
    return render_template('index.html')


@app.route('/video_feed')
def video_feed():
    """Video streaming route for MJPEG."""
    return Response(generate_mjpeg(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route('/api/telemetry')
def get_telemetry():
    """Returns current detailed telemetry metrics as JSON."""
    with frame_lock:
        data = dict(latest_telemetry)
        if mavlink_instance:
            data["drone"] = mavlink_instance.get_detailed_telemetry()
        else:
            conn_str = getattr(config, 'MAVLINK_CONNECTION_STRING', getattr(config, 'SITL_CONNECTION_STRING', 'COM6'))
            data["drone"] = {
                "connected": False,
                "status_label": "STANDALONE (NO PIXHAWK)",
                "port": conn_str,
                "firmware": "N/A",
                "armed": False,
                "mode": "STANDALONE",
                "attitude": {"pitch": 0.0, "roll": 0.0, "yaw": 0.0, "heading": 0},
                "altitude": 0.0,
                "battery": {"voltage": 0.0, "current": 0.0, "level": 0},
                "gps": {"fix_type": "NO GPS", "satellites": 0, "hdop": 99.0},
                "ekf": {"healthy": False, "status_text": "STANDALONE", "report_count": 0},
                "is_armable": False,
                "armable_checks": [],
                "spin_arm": None,
                "last_command_result": None,
            }
            
        data["pid_config"] = {
            "pitch_kp": config.PITCH_KP,
            "yaw_kp": config.YAW_KP,
            "alt_kp": config.ALT_KP,
        }
        return jsonify(data)


@app.route('/api/select_roi', methods=['POST'])
def select_roi():
    """
    Accepts bounding box coordinates (x, y, width, height) submitted
    from web browser canvas mouse drag, and initialises the object tracker.
    """
    global latest_frame, tracker_instance
    data = request.get_json()
    if not data or 'x' not in data or 'y' not in data or 'w' not in data or 'h' not in data:
        return jsonify({"success": False, "error": "Invalid ROI parameters"}), 400

    x = int(data['x'])
    y = int(data['y'])
    w = int(data['w'])
    h = int(data['h'])

    if w < 10 or h < 10:
        return jsonify({"success": False, "error": "ROI must be at least 10 by 10 pixels"}), 400

    with frame_lock:
        if latest_frame is None or tracker_instance is None:
            return jsonify({"success": False, "error": "Tracker or frame unavailable"}), 500

        frame_h, frame_w = latest_frame.shape[:2]
        if x < 0 or y < 0 or x + w > frame_w or y + h > frame_h:
            return jsonify({"success": False, "error": "ROI must be within the live frame"}), 400

        success = tracker_instance.set_roi(latest_frame, (x, y, w, h))

    return jsonify({"success": success, "bbox": [x, y, w, h]})


@app.route('/api/command', methods=['POST'])
def send_command():
    """
    Executes explicit flight and safety commands.
    """
    data = request.get_json()
    cmd = data.get("command")

    if not cmd:
        return jsonify({"success": False, "error": "No command provided"}), 400

    print(f"[WEB API] Command received: {cmd}")

    if cmd == "reset_target":
        with frame_lock:
            if tracker_instance:
                tracker_instance.reset_target()
            if mavlink_instance and mavlink_instance.is_connection_healthy():
                mavlink_instance.hover()
        return jsonify({"success": True, "message": "Target tracking reset. Drone holding position."})

    if cmd == "arm":
        if mavlink_instance and mavlink_instance.is_connection_healthy():
            block_reason = mavlink_instance.get_arm_block_reason()
            if block_reason:
                return jsonify({"success": False, "error": block_reason}), 409
            threading.Thread(target=mavlink_instance.arm, daemon=True).start()
            return jsonify({"success": True, "message": "Arming sequence initiated; no takeoff command was sent."})
        return jsonify({"success": False, "error": "Flight controller not connected"}), 400

    if cmd == "disarm":
        if mavlink_instance and mavlink_instance.is_connection_healthy():
            if not mavlink_instance.vehicle or not mavlink_instance.vehicle.armed:
                return jsonify({"success": False, "error": "Vehicle is already disarmed"}), 409
            threading.Thread(target=mavlink_instance.disarm, daemon=True).start()
            return jsonify({"success": True, "message": "Disarm sequence initiated."})
        return jsonify({"success": False, "error": "Flight controller not connected"}), 400

    if cmd == "takeoff" or cmd == "arm_and_takeoff":
        if mavlink_instance and mavlink_instance.is_connection_healthy():
            if not mavlink_instance.flight_actions_allowed():
                return jsonify({"success": False, "error": "Takeoff is disabled by the active operating profile"}), 403
            
            # If vehicle is disarmed, trigger full arm_and_takeoff sequence
            if not mavlink_instance.vehicle or not mavlink_instance.vehicle.armed:
                threading.Thread(target=mavlink_instance.arm_and_takeoff, daemon=True).start()
                return jsonify({"success": True, "message": "Arm & Takeoff sequence initiated."})
            else:
                threading.Thread(target=mavlink_instance.takeoff, daemon=True).start()
                return jsonify({"success": True, "message": "Takeoff sequence initiated."})
        return jsonify({"success": False, "error": "Flight controller not connected"}), 400

    if cmd == "hover":
        if mavlink_instance and mavlink_instance.is_connection_healthy():
            mavlink_instance.hover()
            return jsonify({"success": True, "message": "Zero-velocity hold command sent."})
        return jsonify({"success": False, "error": "SITL drone not connected"}), 400

    if cmd == "rtl":
        if mavlink_instance and mavlink_instance.is_connection_healthy() and mavlink_instance.vehicle:
            try:
                from dronekit import VehicleMode
                mavlink_instance.vehicle.mode = VehicleMode("RTL")
                print("[INFO] Safety Command: Drone returning to launch (RTL).")
                return jsonify({"success": True, "message": "Return to Launch (RTL) engaged."})
            except Exception as e:
                return jsonify({"success": False, "error": str(e)}), 500
        return jsonify({"success": False, "error": "SITL drone not connected"}), 400

    return jsonify({"success": False, "error": f"Unknown or restricted command: {cmd}"}), 400




def start_web_server(host='127.0.0.1', port=5000):
    """
    Launches the Flask web server in a daemon thread.
    """
    t = threading.Thread(target=lambda: app.run(host=host, port=port, debug=False, use_reloader=False), daemon=True)
    t.start()
    print(f"[INFO] Web Ground Control Station active at http://localhost:{port}")
    return t
