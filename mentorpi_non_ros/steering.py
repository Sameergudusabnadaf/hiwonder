import os
import json
from config import (
    STEERING_SERVO_CENTER,
    STEERING_SERVO_LEFT_MAX,
    STEERING_SERVO_RIGHT_MAX,
    STEERING_ANGLE_MIN,
    STEERING_ANGLE_MAX,
    CHASSIS_SERIAL_PORT,
    CHASSIS_BAUDRATE
)
from motor import MotorController

CALIBRATION_FILE = os.path.join(os.path.dirname(__file__), 'steering_calibration.json')

class SteeringController:
    """
    Ackermann Steering Controller for Hiwonder MentorPi A1.
    Translates degrees into RRC Lite servo PWM pulses and handles safety clamping.
    """
    def __init__(self, motor_controller: MotorController = None):
        self.motor_ctrl = motor_controller or MotorController()
        
        # Load calibration if available
        self.center_offset = 0
        self.load_calibration()

    def load_calibration(self):
        """Loads steering calibration offset from JSON file."""
        if os.path.exists(CALIBRATION_FILE):
            try:
                with open(CALIBRATION_FILE, 'r') as f:
                    data = json.load(f)
                    self.center_offset = data.get("center_offset", 0)
                    print(f"[Steering] Loaded center offset: {self.center_offset} us")
            except Exception as e:
                print(f"[Steering Warning] Failed to load calibration: {e}")

    def save_calibration(self, offset):
        """Saves a new calibration offset value."""
        self.center_offset = int(offset)
        try:
            with open(CALIBRATION_FILE, 'w') as f:
                json.dump({"center_offset": self.center_offset}, f)
            print(f"[Steering] Saved calibration offset: {self.center_offset} us")
        except Exception as e:
            print(f"[Steering Error] Failed to save calibration: {e}")

    def set_steering_angle(self, angle):
        """
        Steers front wheels to the specified angle.
        :param angle: Target angle in degrees (-30 sharp left to +30 sharp right)
        """
        # Clamp input angle within safety bounds
        angle = max(STEERING_ANGLE_MIN, min(STEERING_ANGLE_MAX, angle))
        
        # Map steering angle (-30 to +30 deg) to PWM pulse width (1100 to 1900 us)
        # Center pulse is STEERING_SERVO_CENTER + center_offset
        center_pulse = STEERING_SERVO_CENTER + self.center_offset
        
        # Linear mapping: -30 deg -> LEFT_MAX, +30 deg -> RIGHT_MAX
        if angle < 0:
            # Scale towards left limit
            pulse = center_pulse + (angle / abs(STEERING_ANGLE_MIN)) * (center_pulse - STEERING_SERVO_LEFT_MAX)
        else:
            # Scale towards right limit
            pulse = center_pulse + (angle / STEERING_ANGLE_MAX) * (STEERING_SERVO_RIGHT_MAX - center_pulse)

        # Safety clamp on pulse width
        min_pulse = min(STEERING_SERVO_LEFT_MAX, STEERING_SERVO_RIGHT_MAX)
        max_pulse = max(STEERING_SERVO_LEFT_MAX, STEERING_SERVO_RIGHT_MAX)
        pulse = max(min_pulse, min(max_pulse, int(pulse)))

        # Send command to RRC Lite board (Servo ID 1 typically handles Ackermann steering)
        # Ackermann protocol packet updates the servo control pulse
        cmd = {
            "cmd": "servo",
            "id": 1,
            "angle": int(pulse),  # RRC Lite board accepts raw pulse or converted angle
            "time": 100
        }
        self.motor_ctrl.send_command(cmd)

    def center_wheels(self):
        """Resets wheels to straight center position."""
        self.set_steering_angle(0)

    def close(self):
        self.center_wheels()

if __name__ == "__main__":
    import time
    print("[Test] Starting Steering Controller Test...")
    steering = SteeringController()
    try:
        print("[Test] Steering Center...")
        steering.set_steering_angle(0)
        time.sleep(1.5)
        print("[Test] Steering Max Left...")
        steering.set_steering_angle(-25)
        time.sleep(1.5)
        print("[Test] Steering Max Right...")
        steering.set_steering_angle(25)
        time.sleep(1.5)
        print("[Test] Return to Center...")
        steering.center_wheels()
    finally:
        steering.close()
        print("[Test] Steering Controller closed.")
