import time
import threading
import cv2
from config import CAMERA_WIDTH
from motor import MotorController
from steering import SteeringController
from encoder import EncoderTracker
from camera import ThreadedCamera
from lidar import LidarScanner
from lane_detection import LaneDetector
from obstacle_avoidance import ObstacleAvoidanceManager

class AutonomousDrivingSystem:
    """
    Main Autonomous Controller combining:
      - Visual Lane Tracking
      - LiDAR Obstacle Avoidance Override
      - Closed-Loop Encoder PID Velocity Control
    """
    def __init__(self):
        # 1. Initialize Low-level Actuation
        self.motor_ctrl = MotorController()
        self.steering_ctrl = SteeringController(self.motor_ctrl)
        
        # 2. Initialize Sensors
        self.camera = ThreadedCamera()
        self.lidar = LidarScanner()
        
        # 3. Initialize High-level Logic Engines
        self.encoder_tracker = EncoderTracker(self.motor_ctrl)
        self.lane_detector = LaneDetector()
        self.obstacle_manager = ObstacleAvoidanceManager(self.lidar)
        
        # Operational parameters
        self.base_speed_mps = 0.25  # Target cruise speed: 0.25 m/s
        self.steering_p_gain = 0.08  # Turns pixel error into steering degrees
        
        self.is_active = False
        self.thread = None

    def start(self):
        # Start sensors & background trackers
        self.camera.start()
        self.lidar.start()
        self.encoder_tracker.start()
        
        self.is_active = True
        self.thread = threading.Thread(target=self._control_loop, daemon=True)
        self.thread.start()
        print("[Autonomous] Control loop started successfully.")

    def stop(self):
        self.is_active = False
        if self.thread:
            self.thread.join(timeout=1.0)
            
        # Stopping hardware safely
        self.encoder_tracker.stop()
        self.steering_ctrl.center_wheels()
        self.motor_ctrl.stop()
        
        self.camera.stop()
        self.lidar.stop()
        self.motor_ctrl.close()
        print("[Autonomous] System shutdown safely.")

    def _control_loop(self):
        """Main periodic control loop executing at 20Hz."""
        while self.is_active:
            loop_start = time.time()
            
            # --- 1. Lidar Safety Evaluation ---
            is_safe, sector_blocks = self.obstacle_manager.check_safety()
            
            # --- 2. Camera Visual Path Tracking ---
            frame = self.camera.get_frame()
            error_px, annotated_view = self.lane_detector.process_frame(frame)
            
            target_speed = 0.0
            target_steering = 0.0

            if not is_safe:
                # Emergency override: Obstacle ahead!
                print(f"[Auto Trigger] Obstacle Detected! Brake engaged.")
                target_speed = 0.0
                
                # Determine bypass angle
                target_steering = self.obstacle_manager.calculate_avoidance_steering()
                self.steering_ctrl.set_steering_angle(target_steering)
                
                # Back up slowly if too close
                if sector_blocks["front"]:
                    target_speed = -0.15
            else:
                # Path Clear -> Execute Visual Line Following
                target_speed = self.base_speed_mps
                # Convert error pixels to front wheel steering degrees
                target_steering = int(error_px * self.steering_p_gain)
                
                self.steering_ctrl.set_steering_angle(target_steering)

            # --- 3. Encoder Feedback Velocity Control ---
            self.encoder_tracker.set_target_speed(target_speed)

            # Display window frame (if monitor is present)
            if annotated_view is not None:
                try:
                    cv2.imshow("Autonomous Driving System View", annotated_view)
                    cv2.waitKey(1)
                except Exception:
                    pass

            # Maintain constant control rate (50ms interval = 20Hz)
            elapsed = time.time() - loop_start
            sleep_time = max(0.005, 0.05 - elapsed)
            time.sleep(sleep_time)

if __name__ == "__main__":
    auto_system = AutonomousDrivingSystem()
    print("Press Ctrl+C to stop autonomous driving test.")
    try:
        auto_system.start()
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\nInterrupt received. Stopping...")
    finally:
        auto_system.stop()
        cv2.destroyAllWindows()
