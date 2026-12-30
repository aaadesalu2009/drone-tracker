"""
MAVLink drone controller for ArduPilot / Pixhawk via DroneKit.

Control axes (BODY_NED frame — all relative to drone heading):
  vx        — Pitch forward/backward. Driven by error_area (bounding box scale).
               Positive = forward. Negative = backward.
  vz        — Altitude. Driven by error_y (vertical pixel offset).
               Positive = descend (NED down). Negative = climb.
  yaw_rate  — Yaw rotation. Driven by error_x (horizontal pixel offset).
               Positive = clockwise (right). Negative = counter-clockwise (left).
  vy        — Unused (no lateral strafe needed — yaw handles left/right).
"""

import time
import math
import queue
import logging
import threading

import numpy as np

try:
    import dronekit
    from dronekit import connect, VehicleMode
    from pymavlink import mavutil
    DRONEKIT_AVAILABLE = True
except ImportError:
    DRONEKIT_AVAILABLE = False
    print("[WARNING] dronekit/pymavlink not installed. Run: pip install dronekit pymavlink")

import config
from pid_controller import PIDController

# Shown until the flight controller sends its first STATUSTEXT message
# (ArduPilot only sends those on events, so it may legitimately never arrive).
DEFAULT_STATUS_TEXT = "No flight controller status message received yet"

# Silence verbose MAVLink/DroneKit heartbeat and autopilot status spam
logging.getLogger("dronekit").setLevel(logging.CRITICAL)
logging.getLogger("mavutil").setLevel(logging.CRITICAL)
logging.getLogger("autopilot").setLevel(logging.CRITICAL + 1)


class MAVLinkController:
    """
    Connects to ArduPilot Pixhawk / SITL, handles arming/takeoff, and runs a
    background PID control loop that drives 3-axis velocity commands
    derived from visual tracking errors.
    """

    def __init__(self):
        self.vehicle = None
        self.is_connected = False
        self.connection_error = "Not connected"
        self.last_status_text = DEFAULT_STATUS_TEXT
        self.prearm_failure = None
        self._bypass_applied = False
        # Automatic reconnection state (telemetry radio links stall and recover)
        self._reconnecting = False
        self._last_reconnect_attempt = 0.0
        self._reconnect_lock = threading.Lock()
        # Last async flight-command outcome, surfaced to the Web GCS as a toast
        self.last_command_result = None  # {"command", "ok", "reason", "at"}
        # Prop-spin behaviour (MOT_SPIN_ARM); None until the param arrives
        self._spin_arm = None
        # Number of EKF_STATUS_REPORT messages received on the current link
        self._ekf_report_count = 0

        # Three independent PID controllers — one per control axis
        self.pitch_pid = PIDController(
            config.PITCH_KP, config.PITCH_KI, config.PITCH_KD, config.MAX_PITCH_VELOCITY
        )
        self.yaw_pid = PIDController(
            config.YAW_KP, config.YAW_KI, config.YAW_KD, config.MAX_YAW_VELOCITY
        )
        self.alt_pid = PIDController(
            config.ALT_KP, config.ALT_KI, config.ALT_KD, config.MAX_VERTICAL_VELOCITY
        )
        self.preview_pitch_pid = PIDController(
            config.PITCH_KP, config.PITCH_KI, config.PITCH_KD, config.MAX_PITCH_VELOCITY
        )
        self.preview_yaw_pid = PIDController(
            config.YAW_KP, config.YAW_KI, config.YAW_KD, config.MAX_YAW_VELOCITY
        )
        self.preview_alt_pid = PIDController(
            config.ALT_KP, config.ALT_KI, config.ALT_KD, config.MAX_VERTICAL_VELOCITY
        )

        self.last_time = None
        self.preview_last_time = None
        self.connect()

    # ── Connection ─────────────────────────────────────────────────────────

    def connect(self):
        """
        Opens the initial MAVLink connection in a background thread. If it fails
        (telemetry radio still linking up, flight controller still booting), the
        link is retried automatically by is_connection_healthy() with a backoff,
        so a slow radio link no longer permanently kills the session.
        """
        if not DRONEKIT_AVAILABLE:
            print("[WARNING] DroneKit not available. Running in STANDALONE mode.")
            return
        self._try_reconnect(initial=True)

    def _open_connection(self):
        """
        Blocking open of a new MAVLink connection. Returns the vehicle object
        or raises ConnectionError. Uses a generous heartbeat timeout to avoid
        'Device COMx is dead' issues during parameter sync or EKF init.
        """
        conn_str = getattr(config, 'MAVLINK_CONNECTION_STRING', getattr(config, 'SITL_CONNECTION_STRING', 'COM6'))
        baud_rate = getattr(config, 'MAVLINK_BAUD_RATE', 57600)
        print(f"[INFO] Connecting to Pixhawk / MAVLink vehicle at {conn_str} (baud: {baud_rate})...")
        result = {"vehicle": None, "error": None}

        def _try_connect():
            try:
                vehicle = connect(
                    conn_str,
                    baud=baud_rate,
                    wait_ready=False,
                    timeout=config.CONNECTION_TIMEOUT_SEC,
                    heartbeat_timeout=config.CONNECTION_HEARTBEAT_TIMEOUT_SEC,
                )
                time.sleep(1.5)  # allow first heartbeat + parameter fetch to settle
                result["vehicle"] = vehicle
            except Exception as exc:
                result["error"] = exc

        t = threading.Thread(target=_try_connect, daemon=True)
        t.start()
        # Wait as long as dronekit is willing to wait for the first heartbeat.
        t.join(timeout=config.CONNECTION_TIMEOUT_SEC + config.CONNECTION_HEARTBEAT_TIMEOUT_SEC)
        if result["vehicle"] is not None:
            return result["vehicle"]
        raise ConnectionError(result["error"] or "Connection timed out")

    def _try_reconnect(self, initial: bool = False):
        """
        Automatically re-establish a missing or stale MAVLink link in the
        background. Telemetry radio links routinely stall for a few seconds
        (handshake, retries), so a dropped link is retried instead of giving
        up permanently.
        """
        if not DRONEKIT_AVAILABLE or self._reconnecting:
            return
        if not initial and time.time() - self._last_reconnect_attempt < config.RECONNECT_BACKOFF_SEC:
            return
        with self._reconnect_lock:
            if self._reconnecting:
                return
            self._reconnecting = True
            self._last_reconnect_attempt = time.time()
        threading.Thread(target=self._reconnect_worker, args=(initial,), daemon=True).start()

    def _reconnect_worker(self, initial: bool):
        """Background worker that opens a new connection and re-arms state."""
        try:
            # Release the old handle before opening a new one.
            old = self.vehicle
            self.vehicle = None
            if old is not None:
                try:
                    old.close()
                except Exception:
                    pass
            try:
                vehicle = self._open_connection()
            except Exception as exc:
                self.connection_error = str(exc)
                verb = "Initial connection" if initial else "Reconnect"
                print(f"[WARNING] {verb} failed: {self.connection_error}")
                if initial:
                    print("[WARNING] Running in STANDALONE mode for now — will keep retrying in the background.")
                return
            self.vehicle = vehicle
            self.is_connected = True
            self.connection_error = None
            fw_info = str(self.vehicle.version) if self.vehicle.version else "APM:Copter"
            print(f"[INFO] Connected. Firmware: {fw_info}")
            self._attach_status_listener()
            if config.ALLOW_PREARM_BYPASS:
                self._apply_prearm_bypass()
            else:
                self._restore_arm_checks()
            # Ask for MOT_SPIN_ARM once per link (non-blocking — the value
            # arrives via PARAM_VALUE and is read in get_detailed_telemetry).
            try:
                master = getattr(self.vehicle, "_master", None)
                if master is not None:
                    msg = self.vehicle.message_factory.param_request_read_encode(
                        master.target_system, master.target_component, b"MOT_SPIN_ARM", -1
                    )
                    self.vehicle.send_mavlink(msg)
                    self.vehicle.flush()
            except Exception:
                pass
            # Explicitly request the EXTRA1 stream (includes EKF_STATUS_REPORT)
            # so DroneKit's is_armable / ekf_ok are fed even if the port's
            # SRx_EXTRA1 is configured to 0. Without EKF_STATUS_REPORT those
            # flags stay False forever — Mission Planner reads the same data
            # over its own link, which is why MP says EKF healthy while this
            # app says not armable.
            try:
                if master is not None:
                    msg = self.vehicle.message_factory.request_data_stream_encode(
                        master.target_system, master.target_component,
                        mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, 5, 1
                    )
                    self.vehicle.send_mavlink(msg)
                    self.vehicle.flush()
                    print("[INFO] Requested EXTRA1 stream (EKF_STATUS_REPORT) at 5 Hz.")
            except Exception as exc:
                print(f"[WARNING] Could not request EXTRA1 stream: {exc}")
        finally:
            self._reconnecting = False

    def _mark_connection_lost(self, reason: str):
        """Make link loss explicit and prevent further flight commands."""
        if self.is_connected:
            print(f"[ERROR] MAVLink connection lost: {reason}")
        self.is_connected = False
        self.connection_error = str(reason)
        self._bypass_applied = False  # re-apply the bench bypass on the new link
        self.pitch_pid.reset()
        self.yaw_pid.reset()
        self.alt_pid.reset()

    def is_connection_healthy(self) -> bool:
        """
        Verify that the vehicle is still receiving heartbeats. A missing or
        stale link triggers an automatic background reconnect (with backoff)
        instead of permanently killing the session.
        """
        if not self.is_connected or self.vehicle is None:
            self._try_reconnect()
            return False
        try:
            heartbeat_age = getattr(self.vehicle, "last_heartbeat", None)
            if heartbeat_age is not None and heartbeat_age > config.HEARTBEAT_STALE_TIMEOUT_SEC:
                self._mark_connection_lost(
                    f"heartbeat stale for {heartbeat_age:.1f}s (limit {config.HEARTBEAT_STALE_TIMEOUT_SEC:.1f}s)"
                )
                self._try_reconnect()
                return False
            return True
        except Exception as exc:
            self._mark_connection_lost(f"heartbeat read failed: {exc}")
            self._try_reconnect()
            return False

    def _attach_status_listener(self):
        """Attaches a listener to print STATUSTEXT messages from ArduPilot."""
        if not self.vehicle:
            return
        @self.vehicle.on_message('STATUSTEXT')
        def listener(self_v, name, message):
            text = (str(message.text) if hasattr(message, 'text') else str(message)).strip('\x00')
            self.last_status_text = text
            if text.startswith(("PreArm:", "Arm:")):
                self.prearm_failure = text
            elif any(healthy in text for healthy in ("using GPS", "EKF3 IMU", "EKF2 IMU", "GPS 3D lock", "EKF3 position", "EKF2 position")):
                # Clear any stale prearm_failure when EKF transitions to healthy GPS/position mode
                self.prearm_failure = None
            # Filter out repetitive waiting messages to keep terminal clean
            if "EKF3 waiting" not in text:
                print(f"[FCU STATUS] {text}")

        # EKF_STATUS_REPORT drives DroneKit's is_armable / ekf_ok, but ArduPilot
        # only streams it when the port's SRx_EXTRA1 rate > 0 (telemetry radios
        # are often configured with it at 0). Track how many reports actually
        # arrive so we can distinguish "FCU says unhealthy" from "FCU never
        # sends the message" instead of showing a misleading EKF INITIALIZING.
        self._ekf_report_count = 0
        @self.vehicle.on_message('EKF_STATUS_REPORT')
        def ekf_listener(self_v, name, message):
            self._ekf_report_count += 1

    # ── Safety & Pre-arm Bypass ─────────────────────────────────────────────

    def _apply_prearm_bypass(self):
        """
        Applies an explicitly enabled bench-only pre-arm bypass. RC, GCS, and
        crash failsafes are never changed by this application.

        Waits briefly for ARMING_CHECK to appear in DroneKit's parameter cache
        (the download is async with wait_ready=False) and verifies the write
        actually took effect, so a missed write can't silently pretend success.
        """
        if not self.is_connected or self.vehicle is None or self._bypass_applied:
            return

        bypass_params = {
            'ARMING_CHECK': 0,  # 0 = disable all pre-arm checks
        }
        print("[WARNING] Applying explicitly enabled pre-arm bypass (bench use only)...")
        params = getattr(self.vehicle, "parameters", None)
        for param, value in bypass_params.items():
            try:
                # The parameter download is async (wait_ready=False on connect),
                # so give the cache a few seconds to receive this parameter.
                deadline = time.time() + 6.0
                while params is not None and param not in params and time.time() < deadline:
                    time.sleep(0.25)
                if params is None or param not in params:
                    print(f"[WARNING] Bypass could not be applied: parameter '{param}' not in cache yet.")
                    continue
                params[param] = value
                # Verify the write landed (DroneKit writes are async; confirm value).
                confirmed = params.get(param, wait_ready=False) == value
                if confirmed:
                    print(f"[INFO] Bypass applied: {param} = {value}")
                else:
                    print(f"[WARNING] Bypass write for {param} not confirmed yet (value={params.get(param, wait_ready=False)})")
            except Exception as exc:
                print(f"[WARNING] Bypass failed for {param}: {exc}")

        self._bypass_applied = True
        print("[WARNING] Pre-arm bypass applied; vehicle failsafes were not changed.")

    def _restore_arm_checks(self):
        """
        Enables all standard ArduPilot pre-arm safety checks (ARMING_CHECK = 1)
        via direct MAVLink PARAM_SET message to avoid telemetry parameter cache timeouts.
        """
        if not self.is_connected or self.vehicle is None:
            return
        print("[INFO] Enabling all ArduPilot pre-arm safety checks (ARMING_CHECK = 1)...")
        try:
            # 1. Try DroneKit parameter write
            if hasattr(self.vehicle, "parameters"):
                try:
                    self.vehicle.parameters.set("ARMING_CHECK", 1, wait_ready=False)
                except Exception:
                    pass

            # 2. Send direct MAVLink PARAM_SET message (instant, non-blocking)
            master = getattr(self.vehicle, "_master", None)
            if master is not None and DRONEKIT_AVAILABLE:
                param_id = b"ARMING_CHECK" + b"\x00" * 4  # 16-byte padded char array
                msg = self.vehicle.message_factory.param_set_encode(
                    master.target_system, master.target_component,
                    param_id, 1.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
                )
                self.vehicle.send_mavlink(msg)
                self.vehicle.flush()
            print("[INFO] All pre-arm safety checks ENABLED (ARMING_CHECK = 1 sent).")
        except Exception as exc:
            print(f"[WARNING] Could not send ARMING_CHECK = 1: {exc}")

    def _send_arm_command(self, force: bool = False):
        """
        Sends MAV_CMD_COMPONENT_ARM_DISARM directly to FCU with magic force-arm code (param2 = 21196).
        """
        if not self.is_connection_healthy():
            return
        try:
            self.vehicle.armed = True
        except Exception:
            pass

        try:
            if DRONEKIT_AVAILABLE and hasattr(mavutil.mavlink, 'MAV_CMD_COMPONENT_ARM_DISARM'):
                target_sys = getattr(self.vehicle._master, 'target_system', 1) if hasattr(self.vehicle, '_master') else 1
                target_comp = getattr(self.vehicle._master, 'target_component', 1) if hasattr(self.vehicle, '_master') else 1
                
                msg = self.vehicle.message_factory.command_long_encode(
                    target_sys, target_comp,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    1.0,                       # param1: 1 = arm
                    21196.0 if force else 0.0, # param2: magic force-arm code
                    0, 0, 0, 0, 0
                )
                self.vehicle.send_mavlink(msg)
                self.vehicle.flush()
        except Exception:
            pass

    # ── Flight Commands ─────────────────────────────────────────────────────

    def flight_actions_allowed(self) -> bool:
        """Return whether this explicit configuration permits flight actions."""
        return (not config.DRY_RUN_MODE and config.ALLOW_ARMING
                and config.OPERATING_PROFILE in ("simulation", "real_flight"))

    def preview_command(self, status: str, error_x: float, error_y: float, error_area: float) -> dict:
        """Calculate an isolated, non-transmitted copy of the PID command."""
        if status != "Tracking":
            self.preview_pitch_pid.reset()
            self.preview_yaw_pid.reset()
            self.preview_alt_pid.reset()
            self.preview_last_time = None
            return {"vx": 0.0, "vz": 0.0, "yaw_rate": 0.0}

        now = time.time()
        dt = now - self.preview_last_time if self.preview_last_time else 0.05
        self.preview_last_time = now
        if dt <= 0 or dt > 0.5:
            self.preview_pitch_pid.reset()
            self.preview_yaw_pid.reset()
            self.preview_alt_pid.reset()
            dt = 0.05
        return {
            "vx": round(self.preview_pitch_pid.update(error_area, dt), 3),
            "vz": round(self.preview_alt_pid.update(error_y, dt), 3),
            "yaw_rate": round(self.preview_yaw_pid.update(error_x, dt), 3),
        }

    def _get_prearm_error(self) -> str | None:
        """Return active PreArm failure message if present, or None if last status is healthy."""
        if self.prearm_failure and any(self.prearm_failure.startswith(prefix) for prefix in ("PreArm:", "Arm:", "Denied:")):
            return self.prearm_failure
        return None

    def get_arm_block_reason(self) -> str | None:
        """Return a human-readable reason arming is blocked, or None if arm may proceed."""
        if not self.is_connected or self.vehicle is None:
            return "Flight controller not connected."
        if not self.is_connection_healthy():
            return self.connection_error or "MAVLink link is unhealthy."
        if not self.flight_actions_allowed():
            return "Arming is disabled by the active operating profile or DRY_RUN_MODE."
        if config.REQUIRE_ARMABLE and not getattr(self.vehicle, "is_armable", False):
            prearm_err = self._get_prearm_error()
            return prearm_err or "Vehicle is not armable; check EKF, GPS, and calibration in Mission Planner."
        return None

    def arm(self) -> bool:
        """Arm only; deliberately does not change to GUIDED or command takeoff."""
        block_reason = self.get_arm_block_reason()
        if block_reason:
            print(f"[WARNING] Arming blocked: {block_reason}")
            return False

        try:
            print("[INFO] Setting flight mode to STABILIZE for arming...")
            try:
                self.vehicle.mode = VehicleMode("STABILIZE")
                time.sleep(0.5)
            except Exception:
                pass

            print("[INFO] Arming drone...")
            deadline = time.time() + 8
            while not self.vehicle.armed:
                if time.time() > deadline:
                    print("[WARNING] Arming timeout reached, attempting flight command sequence...")
                    break
                self._send_arm_command(force=config.ALLOW_FORCE_ARMING)
                time.sleep(0.5)

            if not self.vehicle.armed:
                detail = self._get_prearm_error() or "Arming command rejected by flight controller."
                print(f"[ERROR] Arming failed: {detail}")
                self.last_command_result = {"command": "arm", "ok": False, "reason": detail, "at": time.time()}
                return False
            print("[INFO] Drone ARMED successfully!")
            self.last_command_result = {"command": "arm", "ok": True, "reason": "Drone armed successfully", "at": time.time()}
            return True
        except Exception as exc:
            print(f"[ERROR] arm failed: {exc}")
            self.last_command_result = {"command": "arm", "ok": False, "reason": str(exc), "at": time.time()}
            return False

    def takeoff(self, target_altitude: float = None) -> bool:
        """Take off only after a separate, confirmed arm action."""
        if not self.is_connected or self.vehicle is None:
            return False
        if not self.flight_actions_allowed():
            print("[WARNING] Takeoff is disabled by the active operating profile.")
            return False
        if not self.vehicle.armed:
            print("[WARNING] Takeoff rejected: arm the vehicle first.")
            return False
        if target_altitude is None:
            target_altitude = config.TAKEOFF_ALTITUDE

        try:
            # Switch mode to GUIDED for autonomous position/velocity control.
            print("[INFO] Switching to GUIDED for takeoff...")
            try:
                self.vehicle.mode = VehicleMode("GUIDED")
            except Exception:
                pass

            # GUIDED requires a valid position estimate (EKF). Verify the mode
            # change actually took effect before commanding a climb — over a
            # telemetry radio this can lag, so poll briefly.
            guided = False
            deadline = time.time() + 5.0
            while time.time() < deadline:
                mode_name = getattr(getattr(self.vehicle, "mode", None), "name", "")
                if mode_name == "GUIDED":
                    guided = True
                    break
                time.sleep(0.25)
            if not guided:
                detail = self._get_prearm_error() or "Mode change to GUIDED was refused by FCU."
                print(f"[ERROR] Takeoff aborted: GUIDED not engaged — {detail}")
                self.last_command_result = {
                    "command": "takeoff", "ok": False,
                    "reason": f"GUIDED refused — {detail}", "at": time.time(),
                }
                return False

            print(f"[INFO] Initiating takeoff to {target_altitude} m...")
            try:
                self.vehicle.simple_takeoff(target_altitude)
            except Exception as e:
                print(f"[INFO] Takeoff command sent: {e}")

            # Brief climb check so the operator gets immediate feedback.
            time.sleep(1.5)
            try:
                alt = getattr(getattr(self.vehicle.location, "global_relative_frame", None), "alt", 0.0) or 0.0
            except Exception:
                alt = 0.0
            if alt > 0.3:
                reason = f"Takeoff engaged — climbing ({alt:.1f} m)"
            else:
                reason = "Takeoff commanded — GUIDED engaged, waiting for climb"
            self.last_command_result = {"command": "takeoff", "ok": True, "reason": reason, "at": time.time()}
            return True
        except Exception as exc:
            print(f"[ERROR] takeoff failed: {exc}")
            self.last_command_result = {"command": "takeoff", "ok": False, "reason": str(exc), "at": time.time()}
            return False

    def disarm(self) -> bool:
        """Disarm the vehicle — motors stop and the drone will not hold altitude."""
        if not self.is_connection_healthy():
            print("[WARNING] Disarm blocked: MAVLink link is unhealthy.")
            return False
        try:
            print("[INFO] Disarming drone...")
            deadline = time.time() + 8
            while getattr(self.vehicle, "armed", False):
                if time.time() > deadline:
                    print("[WARNING] Disarm timeout reached.")
                    break
                self._send_arm_command(force=False)
                # Send the actual disarm command (param1 = 0).
                try:
                    if DRONEKIT_AVAILABLE and hasattr(mavutil.mavlink, 'MAV_CMD_COMPONENT_ARM_DISARM'):
                        target_sys = getattr(self.vehicle._master, 'target_system', 1) if hasattr(self.vehicle, '_master') else 1
                        target_comp = getattr(self.vehicle._master, 'target_component', 1) if hasattr(self.vehicle, '_master') else 1
                        msg = self.vehicle.message_factory.command_long_encode(
                            target_sys, target_comp,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                            0,
                            0.0,   # param1: 0 = disarm
                            0.0,   # param2: no force
                            0, 0, 0, 0, 0
                        )
                        self.vehicle.send_mavlink(msg)
                        self.vehicle.flush()
                except Exception:
                    pass
                time.sleep(0.5)

            if getattr(self.vehicle, "armed", False):
                detail = self.prearm_failure or self.last_status_text or "Disarming failed"
                print(f"[ERROR] Disarming failed: {detail}")
                self.last_command_result = {"command": "disarm", "ok": False, "reason": detail, "at": time.time()}
                return False
            print("[INFO] Drone DISARMED successfully!")
            self.last_command_result = {"command": "disarm", "ok": True, "reason": "Drone disarmed successfully", "at": time.time()}
            return True
        except Exception as exc:
            print(f"[ERROR] disarm failed: {exc}")
            self.last_command_result = {"command": "disarm", "ok": False, "reason": str(exc), "at": time.time()}
            return False

    def arm_and_takeoff(self, target_altitude: float = None) -> bool:
        """Compatibility helper; Web GCS uses the separate arm/takeoff actions."""
        return self.arm() and self.takeoff(target_altitude)

    def _send_body_velocity(self, vx: float, vy: float, vz: float, yaw_rate: float = 0.0):
        """
        Sends a MAVLink SET_POSITION_TARGET_LOCAL_NED command in BODY_NED frame.
        """
        if config.DRY_RUN_MODE or not self.is_connection_healthy():
            return
        try:
            msg = self.vehicle.message_factory.set_position_target_local_ned_encode(
                0, 0, 0,
                mavutil.mavlink.MAV_FRAME_BODY_NED,
                0x03C7,
                0, 0, 0,        # position (ignored)
                vx, vy, vz,     # velocity m/s
                0, 0, 0,        # acceleration (ignored)
                0,              # yaw (ignored)
                yaw_rate,       # yaw rate rad/s
            )
            self.vehicle.send_mavlink(msg)
            self.vehicle.flush()
        except Exception as exc:
            self._mark_connection_lost(f"velocity command failed: {exc}")

    def hover(self):
        """Zero all velocities — drone holds current position."""
        self._send_body_velocity(0.0, 0.0, 0.0, 0.0)

    # ── Detailed Telemetry Extractor API ────────────────────────────────────

    def get_detailed_telemetry(self) -> dict:
        """
        Safely extracts comprehensive flight, hardware, battery, attitude,
        GPS, and EKF health metrics for the web GCS frontend.
        """
        conn_str = getattr(config, 'MAVLINK_CONNECTION_STRING', getattr(config, 'SITL_CONNECTION_STRING', 'COM6'))
        baud_rate = getattr(config, 'MAVLINK_BAUD_RATE', 57600)

        if not self.is_connection_healthy():
            return {
                "connected": False,
                "status_label": "OFFLINE (MAVLINK LINK LOST)",
                "port": f"{conn_str}:{baud_rate}",
                "firmware": "N/A",
                "armed": False,
                "mode": "STANDALONE",
                "attitude": {"pitch": 0.0, "roll": 0.0, "yaw": 0.0, "heading": 0},
                "altitude": 0.0,
                "battery": {"voltage": 0.0, "current": 0.0, "level": 0},
                "gps": {"fix_type": "NO GPS", "satellites": 0, "hdop": 99.0},
                "ekf": {"healthy": False, "status_text": "TELEMETRY UNAVAILABLE", "report_count": 0},
                "is_armable": False,
                "armable_checks": [],
                "spin_arm": None,
                "prearm_status": self.prearm_failure or self.last_status_text,
                "commandable": False,
                "connection_error": self.connection_error or "Disconnected",
            }

        v = self.vehicle
        try:
            # Pitch, Roll, Yaw in degrees
            pitch_deg = round(math.degrees(v.attitude.pitch), 1) if (v.attitude and v.attitude.pitch is not None) else 0.0
            roll_deg  = round(math.degrees(v.attitude.roll), 1)  if (v.attitude and v.attitude.roll is not None) else 0.0
            yaw_deg   = round(math.degrees(v.attitude.yaw), 1)   if (v.attitude and v.attitude.yaw is not None) else 0.0
            heading   = int(v.heading) if (v.heading is not None) else 0

            # Battery details
            bat_v   = round(v.battery.voltage, 2) if (v.battery and v.battery.voltage) else 0.0
            bat_a   = round(v.battery.current, 2) if (v.battery and v.battery.current) else 0.0
            bat_pct = int(v.battery.level) if (v.battery and v.battery.level is not None) else 0

            # GPS fix & satellite count
            fix_map = {0: "NO GPS", 1: "NO FIX", 2: "2D FIX", 3: "3D FIX", 4: "DGPS", 5: "RTK FLOAT", 6: "RTK FIXED"}
            gps_fix_raw = getattr(v.gps_0, 'fix_type', 0) if v.gps_0 else 0
            gps_fix_str = fix_map.get(gps_fix_raw, "NO GPS")
            gps_sats    = getattr(v.gps_0, 'satellites_visible', 0) if v.gps_0 else 0
            gps_hdop    = round(v.gps_0.eph / 100.0, 2) if (v.gps_0 and hasattr(v.gps_0, 'eph') and v.gps_0.eph) else 99.0

            # EKF Health — distinguish "FCU reports unhealthy" from "FCU never
            # sends EKF_STATUS_REPORT" (DroneKit's is_armable/ekf_ok stay False
            # in the latter case even when the EKF is actually fine).
            ekf_ok = bool(getattr(v, 'ekf_ok', True))
            if self._ekf_report_count > 0:
                ekf_text = "EKF OK" if ekf_ok else "EKF INITIALIZING"
            else:
                ekf_ok = False
                ekf_text = "NO EKF REPORT — check SRx_EXTRA1"

            fw_str = str(v.version) if v.version else "APM:Copter-4.6"
            mode_str = v.mode.name if (v.mode and v.mode.name) else "GUIDED"
            is_armable = bool(v.armed) or bool(getattr(v, 'is_armable', False))
            if v.armed:
                self.prearm_failure = None
            elif is_armable:
                self.prearm_failure = None

            # Mirror DroneKit's is_armable checks (same underlying attributes)
            # so the UI can explain WHY the vehicle is not armable.
            armable_checks = [
                {"label": "Flight mode (not INITIALISING)", "ok": mode_str != "INITIALISING"},
                {"label": "GPS fix (3D or better)", "ok": gps_fix_raw > 1},
                {"label": "EKF position estimate ready", "ok": bool(getattr(v, "_ekf_predposhorizabs", False))},
            ]

            # If no STATUSTEXT has arrived yet, explain what the vehicle is
            # actually waiting on instead of showing the default placeholder.
            pending = [c["label"] for c in armable_checks if not c["ok"]]
            prearm_text = self.prearm_failure or self.last_status_text
            if (not self.prearm_failure
                    and prearm_text == DEFAULT_STATUS_TEXT
                    and pending):
                prearm_text = "Waiting on: " + ", ".join(pending)

            # Prop-spin behaviour (non-blocking read of the param cache; the
            # value was requested on connect and arrives via PARAM_VALUE).
            try:
                params = getattr(v, "parameters", None)
                spin_raw = params.get("MOT_SPIN_ARM", wait_ready=False) if params is not None else None
                spin_arm = int(spin_raw) if spin_raw is not None else None
            except Exception:
                spin_arm = None

            return {
                "connected": True,
                "status_label": f"PIXHAWK ({conn_str})",
                "port": f"{conn_str}:{baud_rate}",
                "firmware": fw_str,
                "armed": bool(v.armed),
                "mode": mode_str,
                "attitude": {
                    "pitch": pitch_deg,
                    "roll": roll_deg,
                    "yaw": yaw_deg,
                    "heading": heading,
                },
                "altitude": round(v.location.global_relative_frame.alt or 0.0, 2),
                "battery": {
                    "voltage": bat_v,
                    "current": bat_a,
                    "level": bat_pct,
                },
                "gps": {
                    "fix_type": gps_fix_str,
                    "satellites": gps_sats,
                    "hdop": gps_hdop,
                },
                "ekf": {
                    "healthy": ekf_ok,
                    "status_text": ekf_text,
                    "report_count": self._ekf_report_count,
                },
                "is_armable": is_armable,
                "armable_checks": armable_checks,
                "spin_arm": spin_arm,
                "last_command_result": self.last_command_result,
                "prearm_status": "VEHICLE ARMED" if v.armed else ("READY TO ARM" if is_armable else prearm_text),
                "commandable": self.flight_actions_allowed(),
                "connection_error": None,
            }
        except Exception as exc:
            self._mark_connection_lost(f"telemetry read failed: {exc}")
            return self.get_detailed_telemetry()

    # ── Background Control Loop ─────────────────────────────────────────────

    def run_control_loop(self, data_queue: queue.Queue, stop_event: threading.Event):
        """
        Background thread: consumes tracking packets from the shared queue
        and converts visual errors into 3-axis velocity commands.
        """
        print("[INFO] MAVLink control thread active.")
        self.pitch_pid.reset()
        self.yaw_pid.reset()
        self.alt_pid.reset()
        self.last_time = time.time()

        while not stop_event.is_set():
            try:
                data = data_queue.get(timeout=config.CONTROL_PACKET_TIMEOUT_SEC)
            except queue.Empty:
                if self.is_connected:
                    self.hover()
                self.pitch_pid.reset()
                self.yaw_pid.reset()
                self.alt_pid.reset()
                self.last_time = None
                continue

            status     = data.get("status",     "Lost")
            error_x    = data.get("error_x",    0)
            error_y    = data.get("error_y",    0)
            error_area = data.get("error_area", 0)

            now = time.time()
            dt = (now - self.last_time) if self.last_time else 0.05
            self.last_time = now

            if dt > 0.5:
                self.pitch_pid.reset()
                self.yaw_pid.reset()
                self.alt_pid.reset()
                dt = 0.05

            vehicle_armed = bool(getattr(self.vehicle, "armed", False)) if self.vehicle else False
            vehicle_mode = getattr(getattr(self.vehicle, "mode", None), "name", "") if self.vehicle else ""
            if status == "Tracking" and self.is_connected and vehicle_armed and vehicle_mode == "GUIDED":
                vx = self.pitch_pid.update(error_area, dt)
                yaw_rate = self.yaw_pid.update(error_x, dt)
                vz = self.alt_pid.update(error_y, dt)
                vy = 0.0

                self._send_body_velocity(vx, vy, vz, yaw_rate)
            else:
                if self.is_connected:
                    self.hover()
                self.pitch_pid.reset()
                self.yaw_pid.reset()
                self.alt_pid.reset()

        print("[INFO] MAVLink control thread shutting down — hovering drone...")
        if self.is_connected and self.vehicle is not None:
            try:
                self.hover()
            except Exception:
                pass
