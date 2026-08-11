import time
import threading
from config import (
    WHEEL_DIAMETER_M,
    ENCODER_TICKS_PER_REV,
    GEAR_RATIO,
    PID_KP,
    PID_KI,
    PID_KD,
    MAX_MOTOR_PWM
)
from motor import MotorController

class EncoderTracker:
    """
    Encoder Reading & Closed-Loop Velocity Controller for Hiwonder MentorPi A1.
    Decodes encoder ticks from the RRC Lite board to calculate speed (m/s), RPM,
    distance, and run a PID speed tracker loop.
    """
    def __init__(self, motor_controller: MotorController):
        self.motor_ctrl = motor_controller
        
        # Telemetry State
        self.left_ticks = 0
        self.right_ticks = 0
        self.prev_left_ticks = 0
        self.prev_right_ticks = 0
        self.last_time = time.time()
        
        self.left_rpm = 0.0
        self.right_rpm = 0.0
        self.left_speed_mps = 0.0
        self.right_speed_mps = 0.0
        
        self.total_dist_left_m = 0.0
        self.total_dist_right_m = 0.0

        # PID Control State
        self.target_speed_mps = 0.0
        self.left_error_sum = 0.0
        self.right_error_sum = 0.0
        self.prev_left_error = 0.0
        self.prev_right_error = 0.0

        self._running = False
        self.thread = None
        self.lock = threading.Lock()

    def start(self):
        """Starts background thread to poll encoders and run PID speed tracker."""
        self._running = True
        self.last_time = time.time()
        self.thread = threading.Thread(target=self._update_loop, daemon=True)
        self.thread.start()
        print("[Encoder] Telemetry & PID thread started.")

    def set_target_speed(self, speed_mps):
        """Sets target velocity in meters per second."""
        with self.lock:
            self.target_speed_mps = speed_mps
            if speed_mps == 0:
                self.left_error_sum = 0.0
                self.right_error_sum = 0.0

    def get_speed_telemetry(self):
        """Returns current velocity metrics."""
        with self.lock:
            return {
                "left_rpm": self.left_rpm,
                "right_rpm": self.right_rpm,
                "left_mps": self.left_speed_mps,
                "right_mps": self.right_speed_mps,
                "left_dist": self.total_dist_left_m,
                "right_dist": self.total_dist_right_m,
                "discrepancy": abs(self.left_speed_mps - self.right_speed_mps)
            }

    def _update_loop(self):
        while self._running:
            # 1. Query the RRC Lite board for encoder data
            # Typically, the RRC board responds with a json data string
            self.motor_ctrl.send_command({"cmd": "get_status"})
            time.sleep(0.05)  # 20Hz update rate
            
            # Read feedback from serial buffer
            if self.motor_ctrl.is_connected and self.motor_ctrl.ser.in_waiting:
                try:
                    line = self.motor_ctrl.ser.readline().decode('utf-8', errors='ignore').strip()
                    if line.startswith("{") and line.endswith("}"):
                        data = json.loads(line)
                        with self.lock:
                            self.left_ticks = data.get("left_enc", self.left_ticks)
                            self.right_ticks = data.get("right_enc", self.right_ticks)
                except Exception:
                    pass

            # Calculate velocities
            self._calculate_metrics()

            # Run Closed-Loop PID logic
            self._run_pid_control()

    def _calculate_metrics(self):
        current_time = time.time()
        dt = current_time - self.last_time
        if dt <= 0.001:
            return
        
        with self.lock:
            # 1. Calculate difference in ticks
            d_left = self.left_ticks - self.prev_left_ticks
            d_right = self.right_ticks - self.prev_right_ticks
            
            # Save current ticks for next cycle
            self.prev_left_ticks = self.left_ticks
            self.prev_right_ticks = self.right_ticks
            self.last_time = current_time

            # 2. Convert ticks to wheel revolutions
            rev_l = d_left / ENCODER_TICKS_PER_REV
            rev_r = d_right / ENCODER_TICKS_PER_REV

            # 3. Calculate RPM (rev per minute)
            self.left_rpm = (rev_l / dt) * 60.0
            self.right_rpm = (rev_r / dt) * 60.0

            # 4. Calculate Linear Speed (m/s) = RPM * pi * diameter / 60
            wheel_circumference = 3.14159 * WHEEL_DIAMETER_M
            self.left_speed_mps = (self.left_rpm * wheel_circumference) / 60.0
            self.right_speed_mps = (self.right_rpm * wheel_circumference) / 60.0

            # 5. Calculate cumulative distance
            self.total_dist_left_m += rev_l * wheel_circumference
            self.total_dist_right_m += rev_r * wheel_circumference

    def _run_pid_control(self):
        """PID Velocity control loop adjusting PWM commands based on target speed."""
        with self.lock:
            if self.target_speed_mps == 0.0:
                self.motor_ctrl.drive_motors(0, 0)
                return

            # Compute errors
            error_l = self.target_speed_mps - self.left_speed_mps
            error_r = self.target_speed_mps - self.right_speed_mps

            # Integral accumulation
            self.left_error_sum += error_l
            self.right_error_sum += error_r

            # Derivative calculations
            d_err_l = error_l - self.prev_left_error
            d_err_r = error_r - self.prev_right_error

            self.prev_left_error = error_l
            self.prev_right_error = error_r

            # Calculate adjustment PID outputs
            pwm_out_l = (PID_KP * error_l) + (PID_KI * self.left_error_sum) + (PID_KD * d_err_l)
            pwm_out_r = (PID_KP * error_r) + (PID_KI * self.right_error_sum) + (PID_KD * d_err_r)

            # Convert to actual motor commands (mapped scale)
            base_pwm = 40  # Feedforward minimum voltage to overcome static friction
            if self.target_speed_mps < 0:
                base_pwm = -40

            left_motor_pwm = base_pwm + int(pwm_out_l * 50)
            right_motor_pwm = base_pwm + int(pwm_out_r * 50)

            # Clamp output commands
            left_motor_pwm = max(-MAX_MOTOR_PWM, min(MAX_MOTOR_PWM, left_motor_pwm))
            right_motor_pwm = max(-MAX_MOTOR_PWM, min(MAX_MOTOR_PWM, right_motor_pwm))

            # Send drive command
            self.motor_ctrl.drive_motors(left_motor_pwm, right_motor_pwm)

    def stop(self):
        self._running = False
        self.set_target_speed(0.0)
        if self.thread:
            self.thread.join(timeout=1.0)
        print("[Encoder] Telemetry thread stopped.")
