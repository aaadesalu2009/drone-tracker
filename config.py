"""
Configuration file — all tunable parameters for the Drone Tracking System.
Only edit this file to change behaviour; no core logic needs touching.
"""

# ── Webcam & UI ──────────────────────────────────────────────────────────────
WEBCAM_INDEX  = 0       # cv2.VideoCapture index (0 = default webcam)

# Operating profile & safety. Defaults match the "bench" row in README.md.
# "bench" never arms/takes off; use "simulation" for SITL or "real_flight"
# only after propellers-off checks. Set DRY_RUN_MODE = False for SITL/flight.
OPERATING_PROFILE = "real_flight"  # "bench", "simulation", or "real_flight"
ALLOW_ARMING = True
ALLOW_FORCE_ARMING = False
ALLOW_PREARM_BYPASS = False  # Full arming checks enabled on Pixhawk FCU (ARMING_CHECK = 1)
# Mirror Mission Planner behaviour: send arm commands directly to Pixhawk FCU
# and let the FCU enforce its own safety checks instead of DroneKit blocking.
REQUIRE_ARMABLE = False
# When True, PID commands are previewed in the Web GCS but never sent over MAVLink.
DRY_RUN_MODE = False
CONTROL_PACKET_TIMEOUT_SEC = 0.35
# How long without a MAVLink heartbeat before the link is treated as lost.
# 3 s was fine for a direct USB cable, but telemetry radios routinely stall
# longer (handshake, retries, 1 Hz heartbeats with drops), so keep ~10 s.
HEARTBEAT_STALE_TIMEOUT_SEC = 10.0
# Seconds to wait between automatic reconnection attempts after a lost link.
RECONNECT_BACKOFF_SEC = 10
WEB_SERVER_HOST = "127.0.0.1"  # Keep flight controls off the LAN by default.
FRAME_WIDTH   = 640     # Capture width  (pixels)
FRAME_HEIGHT  = 480     # Capture height (pixels)
WINDOW_NAME   = "Drone Tracking System (Phase 1)"
TARGET_FPS    = 30      # Target display / processing rate

# ── Pixhawk / MAVLink Connection ─────────────────────────────────────────────
# Physical Telemetry Radio : "COM4" (or "COM3", etc.) with MAVLINK_BAUD_RATE = 57600
# Physical Pixhawk Direct USB: "COM4" with MAVLINK_BAUD_RATE = 115200
# ArduPilot SITL Simulator  : "tcp:127.0.0.1:5762" or "udp:127.0.0.1:14550"
MAVLINK_CONNECTION_STRING = "COM8"  # Telemetry radio on COM8; use udp:127.0.0.1:14550 for SITL
MAVLINK_BAUD_RATE         = 57600     # 57600 for Telemetry Radio, 115200 for USB Cable
SITL_CONNECTION_STRING    = MAVLINK_CONNECTION_STRING  # Backwards compatibility alias
CONNECTION_TIMEOUT_SEC    = 10       # Socket/serial timeout during connect
# Max seconds to wait for the FIRST heartbeat after opening the port. Telemetry
# radios and freshly booted flight controllers can take a while to wake up.
CONNECTION_HEARTBEAT_TIMEOUT_SEC = 30
TAKEOFF_ALTITUDE          = 3        # Default takeoff altitude in metres (safer 3m for physical test)

# ── Flight velocity limits ───────────────────────────────────────────────────
MAX_PITCH_VELOCITY     = 3.0   # Forward/backward speed clamp (m/s)
MAX_YAW_VELOCITY       = 2.0   # Yaw rate clamp (rad/s)
MAX_VERTICAL_VELOCITY  = 2.0   # Climb/descend speed clamp (m/s)

# ── PID — Pitch (depth tracking, error_area → vx) ────────────────────────────
# error_area = target_area - current_area
#   Positive → object shrank (moved farther away) → pitch forward (+vx)
#   Negative → object grew  (moved closer)        → pitch backward (-vx)
PITCH_KP = 0.0003   # Scales pixel² area error to m/s.  Tune this first.
PITCH_KI = 0.00001
PITCH_KD = 0.00005

# ── PID — Yaw (horizontal tracking, error_x → yaw_rate) ─────────────────────
# Positive error_x → target is right of centre → yaw clockwise (+yaw_rate)
YAW_KP = 0.015
YAW_KI = 0.0001
YAW_KD = 0.002

# ── PID — Altitude (vertical tracking, error_y → vz) ────────────────────────
# Positive error_y → target is below centre → descend (+vz in NED)
# Negative error_y → target is above centre → ascend  (-vz in NED)
ALT_KP = 0.012
ALT_KI = 0.0001
ALT_KD = 0.002
