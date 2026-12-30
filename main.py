"""
Drone Tracking System — entry point.
Runs the OpenCV webcam/GUI loop on the main thread, the MAVLink drone
control loop on a background daemon thread, and the Flask Web GCS server,
communicating via thread-safe queues and shared state.
"""
import sys
import time
import queue
import threading

import cv2
import numpy as np

import config
from tracker import DroneObjectTracker
from mavlink_controller import MAVLinkController
from web_server import start_web_server, update_web_state


def main():
    print("==================================================")
    print("      DRONE TRACKING SYSTEM (PHASE 1 SIMULATION)  ")
    print("==================================================")

    # 1. Initialise MAVLink controller (attempts SITL connection internally)
    mavlink_ctrl = MAVLinkController()

    # 2. Thread-safe queue — maxsize=1 keeps only the freshest tracking frame
    tracking_queue = queue.Queue(maxsize=1)
    stop_event = threading.Event()

    # 3. Start the control loop unconditionally — it is safe when disconnected
    # (every command is gated on is_connected) and picks up automatically once
    # the background MAVLink connection/reconnect succeeds.
    control_thread = threading.Thread(
        target=mavlink_ctrl.run_control_loop,
        args=(tracking_queue, stop_event),
        daemon=True,
    )
    control_thread.start()
    if mavlink_ctrl.is_connected:
        print("[INFO] Vehicle connected. It remains disarmed until an explicit Web GCS command.")
    else:
        print("[INFO] No MAVLink link yet — webcam-only until the radio/FCU connects (auto-retrying in background).")

    # 4. Open webcam
    cap = cv2.VideoCapture(config.WEBCAM_INDEX)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  config.FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.FRAME_HEIGHT)

    webcam_available = cap.isOpened()
    if not webcam_available:
        print(f"[WARNING] Could not open webcam index {config.WEBCAM_INDEX}.")
        if not mavlink_ctrl.is_connected:
            print("[ERROR] Neither webcam nor SITL available. Exiting.")
            sys.exit(1)
        print("[INFO] No webcam — feed will show blank canvas.")

    active_feed = "Webcam"

    # 5. Create display window and tracker overlay helper
    cv2.namedWindow(config.WINDOW_NAME, cv2.WINDOW_NORMAL)
    tracker_gui = DroneObjectTracker(window_name=config.WINDOW_NAME)

    # 6. Launch Web Ground Control Station Server (http://localhost:5000)
    start_web_server(host=config.WEB_SERVER_HOST, port=5000)

    print("\n--- Controls ---")
    print("  Q : Quit application")
    print("  R : Draw / Reset target bounding box")
    print("  C : (reserved for future camera toggle)")
    print("  Web GCS Active at http://localhost:5000")
    print("----------------\n")

    frame_delay = 1.0 / config.TARGET_FPS

    try:
        while not stop_event.is_set():
            start_time = time.time()

            # ── A. Grab frame ────────────────────────────────────────────
            if webcam_available:
                ret, frame = cap.read()
                if not ret or frame is None:
                    frame = np.zeros(
                        (config.FRAME_HEIGHT, config.FRAME_WIDTH, 3), dtype=np.uint8
                    )
                    cv2.putText(
                        frame, "Webcam Frame Lost",
                        (50, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2,
                    )
            else:
                frame = np.zeros(
                    (config.FRAME_HEIGHT, config.FRAME_WIDTH, 3), dtype=np.uint8
                )
                cv2.putText(
                    frame, "Webcam Unavailable",
                    (50, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2,
                )

            # ── B. Update tracker ────────────────────────────────────────
            success    = False
            bbox       = None
            centroid   = None
            error_x    = 0
            error_y    = 0
            error_area = 0

            result = tracker_gui.update(frame)
            if result[0]:  # success flag
                success, bbox, centroid, error_x, error_y, error_area = result

            # ── C. Push tracking packet to MAVLink thread ────────────────
            if mavlink_ctrl.is_connected:
                if not tracking_queue.empty():
                    try:
                        tracking_queue.get_nowait()
                    except queue.Empty:
                        pass

                tracking_queue.put({
                    "status":     "Tracking" if success else "Lost",
                    "error_x":    error_x,    # → yaw left/right
                    "error_y":    error_y,    # → altitude up/down
                    "error_area": error_area, # → pitch forward/backward
                })

            # ── D. Draw HUD overlay ──────────────────────────────────────
            tracker_gui.draw_hud(
                frame, success, centroid,
                error_x, error_y, error_area,
                camera_source=active_feed,
            )

            # ── E. Push frame & telemetry state to Web Server ────────────
            telemetry_data = {
                "status": "Tracking" if success else "Lost",
                "error_x": error_x,
                "error_y": error_y,
                "error_area": error_area,
                "bbox": bbox,
                "dry_run": config.DRY_RUN_MODE,
                "command_preview": mavlink_ctrl.preview_command(
                    "Tracking" if success else "Lost", error_x, error_y, error_area
                ),
            }
            update_web_state(frame, telemetry_data, tracker_gui, mavlink_ctrl)

            # ── F. Show local frame ──────────────────────────────────────
            cv2.imshow(config.WINDOW_NAME, frame)

            # ── G. Keyboard input ────────────────────────────────────────
            key = cv2.waitKey(1) & 0xFF

            if key in (ord('q'), ord('Q')):
                print("[INFO] Quit key pressed. Exiting...")
                break

            elif key in (ord('r'), ord('R')):
                tracker_gui.reset_target()
                if mavlink_ctrl.is_connected:
                    mavlink_ctrl.hover()
                tracker_gui.start_selection(frame)

            elif key in (ord('c'), ord('C')):
                print("[INFO] Camera toggle: only webcam feed is available in MAVLink mode.")

            # ── H. FPS cap ───────────────────────────────────────────────
            elapsed    = time.time() - start_time
            sleep_time = max(0.001, frame_delay - elapsed)
            time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("[INFO] Keyboard interrupt — cleaning up...")

    finally:
        print("[INFO] Shutting down...")
        stop_event.set()

        if control_thread is not None and control_thread.is_alive():
            control_thread.join(timeout=2.0)

        if webcam_available:
            cap.release()

        cv2.destroyAllWindows()
        print("[INFO] Shutdown complete.")


if __name__ == "__main__":
    main()
