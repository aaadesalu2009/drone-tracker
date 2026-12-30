"""
AirSim drone client interface, handling connection, arming, takeoff,
telemetry, front camera image retrieval, and PID-controlled flight maneuvers.
"""
import time
import queue
import logging
import threading
import numpy as np
import airsim

import config
from pid_controller import PIDController

# Suppress noisy internal tornado socket warnings produced by msgpack-rpc-python
# when AirSim is not reachable. These are expected and handled gracefully.
logging.getLogger("tornado.general").setLevel(logging.CRITICAL)
logging.getLogger("tornado.application").setLevel(logging.CRITICAL)


class AirSimController:
    """
    Manages API control of the AirSim multirotor simulation drone.
    Calculates control inputs using PID controllers based on frame errors.
    """
    def __init__(self):
        self.client = None
        self.is_connected = False

        # Initialize PID controllers
        self.yaw_pid = PIDController(config.YAW_KP, config.YAW_KI, config.YAW_KD, config.YAW_MAX_LIMIT)
        self.alt_pid = PIDController(config.ALT_KP, config.ALT_KI, config.ALT_KD, config.ALT_MAX_LIMIT)

        self.last_time = None

        # Connect to client
        self.connect()

    def connect(self):
        """
        Attempts to connect to the AirSim simulator with a short timeout.
        Uses a background thread to enforce the timeout so startup doesn't
        block indefinitely when the simulator is not running.
        """
        print(f"[INFO] Connecting to AirSim at {config.AIRSIM_IP}:{config.AIRSIM_PORT}...")

        connection_result = {"success": False, "error": None}

        def _try_connect():
            try:
                client = airsim.MultirotorClient(ip=config.AIRSIM_IP, port=config.AIRSIM_PORT)
                client.confirmConnection()
                connection_result["success"] = True
                connection_result["client"] = client
            except Exception as e:
                connection_result["error"] = e

        thread = threading.Thread(target=_try_connect, daemon=True)
        thread.start()
        # Wait up to CONNECTION_TIMEOUT_SEC seconds before giving up
        thread.join(timeout=config.CONNECTION_TIMEOUT_SEC)

        if connection_result["success"]:
            self.client = connection_result["client"]
            self.is_connected = True
            print("[INFO] AirSim connection established successfully.")
        else:
            err = connection_result.get("error") or "Connection timed out"
            print(f"[WARNING] Could not connect to AirSim: {err}")
            print("[WARNING] Running in STANDALONE mode (webcam tracking only, bypassing drone flight control).")
            self.is_connected = False
            self.client = None

    def arm_and_takeoff(self) -> bool:
        """
        Enables API control, arms the drone, and takes off to the default hover altitude.
        
        Returns:
            True if takeoff completed successfully, False otherwise.
        """
        if not self.is_connected or self.client is None:
            return False
            
        try:
            print("[INFO] Requesting API control...")
            self.client.enableApiControl(True)
            
            print("[INFO] Arming drone...")
            self.client.armDisarm(True)
            
            print("[INFO] Taking off...")
            self.client.takeoffAsync().join()
            
            # Hover at defaults
            print(f"[INFO] Climbing to target default hover altitude of {config.DEFAULT_ALTITUDE}m...")
            # Note: Z-axis is negative in NED coordinate system (upward is negative)
            self.client.moveToZAsync(-config.DEFAULT_ALTITUDE, velocity=1.0).join()
            
            print("[INFO] Takeoff complete. Drone is holding position.")
            return True
        except Exception as e:
            print(f"[ERROR] Takeoff sequence failed: {e}")
            return False

    def hover(self):
        """
        Commands the drone to halt horizontal motion and hover at its current position.
        """
        if not self.is_connected or self.client is None:
            return
        try:
            self.client.hoverAsync()
        except Exception as e:
            print(f"[ERROR] Hover command failed: {e}")

    def send_velocity(self, vx: float, vy: float, vz: float, yaw_rate: float):
        """
        Commands drone to move at specific velocities.
        
        Args:
            vx: Forward velocity in m/s (positive forward)
            vy: Lateral velocity in m/s (positive right)
            vz: Vertical velocity in m/s (positive down / negative up)
            yaw_rate: Yaw angular speed in rad/s (positive clockwise / turning right)
        """
        if not self.is_connected or self.client is None:
            return
        try:
            # Send movement commands asynchronously (non-blocking) to update every control cycle
            self.client.moveByVelocityAsync(
                vx, vy, vz,
                duration=0.1,  # Short duration to allow continuous updating
                drivetrain=airsim.DrivetrainType.MaxDegreeOfFreedom,
                yaw_mode=airsim.YawMode(is_rate=True, yaw_or_rate=yaw_rate)
            )
        except Exception as e:
            print(f"[ERROR] Send velocity command failed: {e}")

    def get_camera_frame(self) -> np.ndarray:
        """
        Pulls an uncompressed image frame from the front-facing camera of the drone.
        
        Returns:
            numpy.ndarray: The frame as a BGR image, or None if image retrieval failed.
        """
        if not self.is_connected or self.client is None:
            return None
            
        try:
            # Request scene image from front-facing camera as an uncompressed RGB/BGR image
            responses = self.client.simGetImages([
                airsim.ImageRequest("front_center", airsim.ImageType.Scene, False, False)
            ])
            
            if not responses or len(responses) == 0:
                return None
                
            response = responses[0]
            
            # Check for invalid image data dimensions
            if response.width == 0 or response.height == 0:
                return None
                
            # Convert binary byte buffer into numpy 1D array
            img1d = np.frombuffer(response.image_data_uint8, dtype=np.uint8)
            
            # Ensure correct frame byte count (height * width * 3 channels)
            if len(img1d) != response.height * response.width * 3:
                return None
                
            # Reshape 1D array into 3D BGR shape (height, width, channels)
            img_bgr = img1d.reshape(response.height, response.width, 3)
            return img_bgr
        except Exception as e:
            print(f"[ERROR] Failed to retrieve AirSim camera frame: {e}")
            return None

    def run_control_loop(self, data_queue: queue.Queue, stop_event: threading.Event):
        """
        Background controller loop that receives tracking updates via a thread-safe Queue,
        computes PID velocity outputs, and sends commands to the AirSim drone client.
        
        Args:
            data_queue: Shared queue containing tracking info dictionaries.
            stop_event: Threading event to signal shutting down this worker.
        """
        print("[INFO] AirSim control thread started.")
        
        # Ensure we reset PID states on start
        self.yaw_pid.reset()
        self.alt_pid.reset()
        self.last_time = time.time()
        
        while not stop_event.is_set():
            try:
                # Retrieve latest tracking packet with timeout (blocking)
                # If no packets are received, we timeout and send a hover command
                tracking_data = data_queue.get(timeout=0.2)
            except queue.Empty:
                # If queue is empty for too long, safety feature: hold position
                if self.is_connected:
                    self.hover()
                self.yaw_pid.reset()
                self.alt_pid.reset()
                self.last_time = None
                continue
                
            # Parse queue data
            status = tracking_data.get("status", "Lost")
            error_x = tracking_data.get("error_x", 0)
            error_y = tracking_data.get("error_y", 0)
            
            # Connect time delta (dt)
            current_time = time.time()
            if self.last_time is None:
                dt = 0.05  # Standard default fallback (20 FPS equivalent)
            else:
                dt = current_time - self.last_time
                
            self.last_time = current_time
            
            # Reset PIDs if dt is abnormally large (e.g. system lag, pause)
            if dt > 0.5:
                self.yaw_pid.reset()
                self.alt_pid.reset()
                dt = 0.05
                
            # Execute control logic
            if status == "Tracking" and self.is_connected:
                # Compute PID commands
                # error_x > 0 -> target is on right -> yaw right (positive angular velocity)
                yaw_rate = self.yaw_pid.update(error_x, dt)
                
                # error_y < 0 -> target is in upper frame -> drone needs to move up (negative vz in NED)
                # vz = Kp * error_y. If error_y is negative, vz is negative.
                vz = self.alt_pid.update(error_y, dt)
                
                # Move drone forward and adjust height & rotation to lock target
                vx = config.FORWARD_VELOCITY
                vy = 0.0
                
                self.send_velocity(vx, vy, vz, yaw_rate)
            else:
                # Hover if target lost
                if self.is_connected:
                    self.hover()
                self.yaw_pid.reset()
                self.alt_pid.reset()

        # Shutdown sequence
        print("[INFO] AirSim control thread shutting down. Ordering drone to hover...")
        if self.is_connected:
            try:
                self.hover()
                # Optional: disarm drone or release control
                # self.client.enableApiControl(False)
            except Exception:
                pass
