import serial
import json
import threading
from config import CHASSIS_SERIAL_PORT, CHASSIS_BAUDRATE, MAX_MOTOR_PWM

class MotorController:
    """
    Low-level DC Drive Motor Controller for Hiwonder MentorPi A1.
    Controls the speed of two encoder motors via the RRC Lite STM32 board.
    """
    def __init__(self, port=CHASSIS_SERIAL_PORT, baudrate=CHASSIS_BAUDRATE):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.is_connected = False
        self.lock = threading.Lock()
        self.connect()

    def connect(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            self.is_connected = True
            print(f"[Motor] Connected to RRC Lite board on {self.port} at {self.baudrate} baud.")
        except Exception as e:
            print(f"[Motor Warning] Failed to connect on {self.port}: {e}")
            print("[Motor Warning] Entering SIMULATION mode.")
            self.is_connected = False

    def send_command(self, cmd_dict):
        """Encodes and writes command dictionary to the serial port."""
        cmd_str = json.dumps(cmd_dict) + "\n"
        if self.is_connected and self.ser and self.ser.is_open:
            with self.lock:
                try:
                    self.ser.write(cmd_str.encode('utf-8'))
                    self.ser.flush()
                except Exception as e:
                    print(f"[Motor Error] Write failed: {e}")
        else:
            # Print simulation logs to console for debugging when not on robot
            pass

    def drive_motors(self, left_speed, right_speed, steering_angle=0):
        """
        Drives the two motors independently.
        :param left_speed: Left wheel speed (-MAX_MOTOR_PWM to MAX_MOTOR_PWM)
        :param right_speed: Right wheel speed (-MAX_MOTOR_PWM to MAX_MOTOR_PWM)
        :param steering_angle: Current steering angle to keep wheels tracked
        """
        left_speed = int(max(-MAX_MOTOR_PWM, min(MAX_MOTOR_PWM, left_speed)))
        right_speed = int(max(-MAX_MOTOR_PWM, min(MAX_MOTOR_PWM, right_speed)))

        cmd = {
            "cmd": "motors",
            "m1_speed": left_speed,
            "m2_speed": right_speed,
            "angle": int(steering_angle)
        }
        self.send_command(cmd)

    def stop(self):
        """Stops both drive motors."""
        self.drive_motors(0, 0, 0)

    def close(self):
        self.stop()
        if self.is_connected and self.ser:
            self.ser.close()

if __name__ == "__main__":
    # Self-test block
    import time
    print("[Test] Starting Motor Controller Self-Test...")
    controller = MotorController()
    try:
        print("[Test] Motors Forward...")
        controller.drive_motors(30, 30)
        time.sleep(1.5)
        print("[Test] Motors Reverse...")
        controller.drive_motors(-30, -30)
        time.sleep(1.5)
        print("[Test] Stopping...")
        controller.stop()
    finally:
        controller.close()
        print("[Test] Motor Controller closed.")
