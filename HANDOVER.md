# Autonomous Drone Tracking & Control System — Handover & Technical Documentation

## 1. Executive Summary & System Overview

The **Autonomous Drone Tracking System** is an end-to-end Computer Vision (CV) and MAVLink flight control stack designed to run on a ground station laptop connected to an **ArduPilot Pixhawk** flight controller (or SITL simulator). 

The system captures real-time video, tracks user-selected target objects, computes 3-axis spatial tracking errors (Yaw offset $X$, Altitude offset $Y$, and Bounding Box Depth Area $\Delta Area$), and translates these errors via PID controllers into body-relative MAVLink velocity vector commands (`SET_POSITION_TARGET_LOCAL_NED`) sent to the Pixhawk.

```
 ┌─────────────────────────────────────────────────────────────────────────────┐
 │                            LAPTOP / GROUND STATION                          │
 │                                                                             │
 │ ┌──────────────────┐    ┌─────────────────────┐    ┌─────────────────────┐ │
 │ │  OpenCV Feed &   │───►│ DroneObjectTracker  │───►│   PID Controller    │ │
 │ │  Webcam Stream   │    │  (CSRT + Re-ID)     │    │ (Yaw, Pitch, Alt)   │ │
 │ └──────────────────┘    └─────────────────────┘    └──────────┬──────────┘ │
 │                                                               │             │
 │ ┌──────────────────┐                                          ▼             │
 │ │  Flask Web GCS   │◄───────────────────────────────── MAVLink Controller   │
 │ │ (localhost:5000) │                                (DroneKit / PyMAVLink)   │
 │ └──────────────────┘                                          │             │
 └───────────────────────────────────────────────────────────────┼─────────────┘
                                                                 │ (USB / Telemetry Radio)
                                                                 ▼
 ┌─────────────────────────────────────────────────────────────────────────────┐
 │                         DRONE / PIXHAWK HARDWARE                            │
 │                                                                             │
 │                        [Pixhawk Flight Controller]                          │
 │                    ├── ArduCopter 4.6.2 Autopilot Firmware                  │
 │                    ├── IMU Gyros / Accels & Barometer                       │
 │                    └── ESCs & Motors                                        │
 └─────────────────────────────────────────────────────────────────────────────┘
```

---

## 2. File & Directory Structure

```
drone_tracker/
├── main.py                  # System entry point: thread orchestration, Video capture & HUD
├── tracker.py               # Visual Object Tracker (OpenCV CSRT + Re-ID template matching)
├── mavlink_controller.py    # MAVLink/DroneKit interface, PID control loop & Telemetry extractor
├── pid_controller.py        # Independent 3-axis PID (Proportional-Integral-Derivative) controller
├── web_server.py            # Flask Web Server providing MJPEG streaming & GCS REST APIs
├── config.py                # Central configuration (COM ports, baud rates, PID gains, limits)
├── requirements.txt         # Dependencies (opencv-contrib-python, dronekit, pymavlink, pyserial, flask)
└── templates/
    └── index.html           # Modern aerospace Ground Control Station (GCS) Web Interface
```

---

## 3. Module Responsibilities

### `main.py`
* Orchestrates three concurrent threads:
  1. Main Thread: Video capture loop (`cv2.VideoCapture`), OpenCV tracker updates, local HUD window display.
  2. MAVLink Background Daemon Thread: Velocity command streaming loop.
  3. Web Server Daemon Thread: Serves GCS web dashboard on `http://localhost:5000`.

### `tracker.py` (`DroneObjectTracker`)
* Features CSRT tracking (with fallback to MIL) for precision target tracking.
* Includes automatic **Out-of-Frame Re-Identification**: stores a visual image template of the target; if occlusion or frame exit occurs, it performs normalised cross-correlation template matching across the full frame to re-acquire the target automatically upon re-entry.
* Thread-safe `reset_target()` method to disengage tracking and safely clear bounding boxes without crashing active video frames.

### `mavlink_controller.py` (`MAVLinkController`)
* Connects to Pixhawk via DroneKit over serial (`COM4`/`COM6`) or network TCP/UDP (SITL).
* Runs a 3-axis velocity loop driving:
  * **$V_x$ (Pitch):** Forward/Backward velocity derived from target bounding box area error.
  * **$V_z$ (Altitude):** Vertical climb/descent velocity derived from vertical pixel error $Y$.
  * **Yaw Rate:** Clockwise/CCW rotational velocity derived from horizontal pixel error $X$.
* Exposes `get_detailed_telemetry()` returning hardware connection status, Roll/Pitch/Yaw tilt angles, relative altitude, battery voltage, GPS fix state, satellite count, HDOP, and EKF health.

### `web_server.py` & `templates/index.html`
* Serves a responsive aerospace Ground Control Station (GCS) at `http://localhost:5000`.
* Displays:
  * **Hardware Status Badges:** Pixhawk Link, Armed State, GPS Fix Type, EKF Health.
  * **Summary Metrics Grid:** Connection Details, Pitch/Roll Tilt Angles, Altitude & Mode, Battery Voltage.
  * **Live Video Feed Viewport:** Interactive HTML5 canvas overlay allowing mouse drag-to-select target ROI.
  * **Diagnostics Table:** Real-time detailed telemetry update every 200 ms.
  * **Flight & Safety Controls:** `Arm & Takeoff (3m)`, `Hold / Hover`, `Return to Launch (RTL)`, and `Reset Target`.

---

## 4. Hardware Connection & Setup

1. **Telemetry Radio (Wireless Flight Testing - Recommended):**
   * Plug the USB Telemetry dongle into the laptop (`COM4` or `COM6`).
   * Connect drone telemetry transceiver to Pixhawk `TELEM1` or `TELEM2`.
   * Set `MAVLINK_BAUD_RATE = 57600` in `config.py`.

2. **USB Cable (Bench Testing):**
   * Plug micro-USB / Type-C directly from laptop to Pixhawk.
   * Set `MAVLINK_BAUD_RATE = 115200` in `config.py`.

3. **Port Configuration (`config.py`):**
   ```python
   MAVLINK_CONNECTION_STRING = "COM6"  # Set to your Windows Device Manager COM Port
   MAVLINK_BAUD_RATE         = 115200  # 115200 for direct USB, 57600 for Telemetry Radio
   ```

---

## 5. Operations Guide

### Bench Testing (Desk Test — PROPELLERS OFF!)
1. Open terminal in project directory:
   ```cmd
   .venv\Scripts\python main.py
   ```
2. Open `http://localhost:5000` in your web browser.
3. Click **🚀 Arm & Takeoff (3m)**. Terminal will confirm `[INFO] Drone ARMED successfully!`.
4. Click and drag a box on the live video stream to lock onto any object.
5. Move the object in front of the camera and observe real-time error trajectories and telemetry.
6. Click **Reset Target** to disengage tracking and command position hold (`hover()`).

### Outdoor Flight Testing (PROPELLERS ON)
1. Mount USB camera to drone frame facing forward.
2. Turn ON physical RC Transmitter in `ALT_HOLD` or `STABILIZE` mode.
3. Power on drone battery and wait ~30 seconds for 3D GPS lock (solid green LED).
4. Run `.venv\Scripts\python main.py` and navigate to `http://localhost:5000`.
5. Click **Arm & Takeoff (3m)**. The drone will arm, climb to 3 meters, and hover.
6. Drag ROI box on live feed to track target object outdoors.
7. **Safety Interventions:**
   * Click **Reset Target** on web GCS to freeze tracking and hover.
   * Click **Return to Launch (RTL)** to automatically return and land at launch site.
   * Flip physical RC transmitter mode switch at any time for 100% immediate manual override.

---

## 6. Troubleshooting & Technical Reference

| Symptom | Cause | Solution |
| :--- | :--- | :--- |
| `No module named 'serial'` | `pyserial` missing in Python env | Run `.venv\Scripts\pip install pyserial` |
| `FileNotFoundError: The system cannot find the file specified (COM5)` | Incorrect COM port number or unplugged cable | Check **Device Manager -> Ports (COM & LPT)** and update `MAVLINK_CONNECTION_STRING` in `config.py` |
| `Device COMx is dead` | Serial heartbeat timeout or parameter spamming | Handled in `mavlink_controller.py` with 30s heartbeat timeout and single-pass parameter bypass |
| `Arm: AHRS: EKF3 Roll/Pitch inconsistent` | Dual IMUs uncalibrated or tilted during power-up | Keep drone flat on desk for 15s after power-up; perform Accel Calibration in Mission Planner if needed |
