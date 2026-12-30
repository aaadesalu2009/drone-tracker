# Autonomous Drone Tracker

A computer-vision prototype that tracks an operator-selected object in a camera feed and, when explicitly enabled, converts its image position and apparent size into MAVLink velocity commands for an ArduPilot vehicle or SITL.

The system has a local OpenCV view and a Flask Ground Control Station at `http://127.0.0.1:5000`. It supports CSRT/MIL tracking (with KCF fallback if CSRT is unavailable), target re-identification, yaw/altitude/depth PID control, telemetry, ROI selection, hover/reset, and RTL.

## Demo

Web Ground Control Station (simulated feed):

![Web Ground Control Station](docs/web_gcs.png)

Local tracker HUD (simulated feed):

![Tracker HUD](docs/tracker_hud.png)

## Safety first

This is prototype flight-control software, not a certified safety system. The default configuration is `bench`: it can connect and display telemetry/video but **cannot arm or take off**, and **does not transmit motion commands** to the vehicle. Startup never arms or takes off, and this app does not disable RC, GCS, or crash failsafes.

Before physical testing: remove propellers for bench tests, confirm a working RC/manual override, configure ArduPilot failsafes in the flight controller, verify the selected COM port, and test in SITL first. Do not enable force arming or pre-arm bypass for a vehicle that will fly.

## Setup

Use Python 3.10 or 3.11, then install dependencies:

```powershell
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python main.py
```

Set the connection in `config.py`:

```python
MAVLINK_CONNECTION_STRING = "COM6"  # or udp:127.0.0.1:14550 for SITL
MAVLINK_BAUD_RATE = 115200
```

## Operating profiles

Configure these values in `config.py` before launch:

| Use case | `OPERATING_PROFILE` | `ALLOW_ARMING` | `DRY_RUN_MODE` |
| --- | --- | --- | --- |
| Camera/Pixhawk bench test | `"bench"` | `False` | `True` |
| ArduPilot SITL | `"simulation"` | `True` | `False` |
| Physical flight | `"real_flight"` | `True` | `False` |

- **`OPERATING_PROFILE`**: `"bench"` blocks arming and takeoff regardless of other flags. Only `"simulation"` and `"real_flight"` permit flight actions.
- **`ALLOW_ARMING`**: Must be `True` for arm/takeoff buttons to work (in addition to a non-bench profile).
- **`DRY_RUN_MODE`**: When `True`, PID commands are calculated and shown in the Web GCS but **never sent** over MAVLink. Default is `True` for bench; set `False` before SITL or physical flight.

`ALLOW_FORCE_ARMING` and `ALLOW_PREARM_BYPASS` stay `False` by default. The latter is only for a controlled propellers-off bench environment and does not alter flight failsafes. The Web GCS binds to `127.0.0.1` by default; do not expose its flight-control endpoints to a network without authentication.

## Operation

1. Start the application and open `http://127.0.0.1:5000`.
2. Drag on the video feed to select the target. Press `R` in the local window for local ROI selection.
3. In a profile that allows it (`simulation` or `real_flight` with `ALLOW_ARMING = True` and `DRY_RUN_MODE = False`), use the Web GCS to arm and take off. Velocity tracking is only sent while the vehicle is armed, in `GUIDED` mode, and a target is actively tracked.
4. Use **Reset Target** to stop tracking and command zero velocity; use **RTL** as the flight safety command (requires an active MAVLink connection).

`Q` quits the local application. Loss of the target or a stale control packet resets the PID controllers and commands zero velocity.

## Architecture

`camera -> OpenCV tracker -> pixel/area errors -> PID -> MAVLink BODY_NED velocity command`

- `main.py`: capture loop and thread orchestration
- `tracker.py`: selection, CSRT/MIL tracking (KCF fallback), re-identification
- `pid_controller.py`: PID math with integral windup protection and output clamping
- `mavlink_controller.py`: vehicle connection, safety gates, telemetry, control loop
- `web_server.py`: browser GCS, MJPEG stream, telemetry and command APIs
- `config.py`: connection, profile, safety, and PID settings
- `templates/index.html`: Web GCS dashboard (video, telemetry, flight controls)
