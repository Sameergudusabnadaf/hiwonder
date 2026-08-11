import serial
import json
import threading
import time
from config import CHASSIS_SERIAL_PORT, CHASSIS_BAUDRATE, MAX_MOTOR_PWM, CANDIDATE_PORTS

class MotorController:
    """
    Low-level DC Drive Motor Controller for Hiwonder MentorPi A1.
    Controls the speed of two encoder motors via the RRC Lite STM32 board.
    Supports automatic serial port detection.
    """
    def __init__(self, port=CHASSIS_SERIAL_PORT, baudrate=CHASSIS_BAUDRATE):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.is_connected = False
        self.lock = threading.Lock()
        self.connect()

    def connect(self):
        # Create a list of ports starting with self.port followed by candidates
        ports_to_try = [self.port] + [p for p in CANDIDATE_PORTS if p != self.port]
        
        print("[Motor] Attempting connection to RRC Lite controller...")
        for p in ports_to_try:
            try:
                # Open with small timeout to scan quickly
                ser_test = serial.Serial(p, self.baudrate, timeout=0.1)
                
                # Send status query command
                test_cmd = json.dumps({"cmd": "get_status"}) + "\n"
                ser_test.write(test_cmd.encode('utf-8'))
                ser_test.flush()
                
                # Wait briefly and read response
                time.sleep(0.15)
                if ser_test.in_waiting:
                    resp = ser_test.readline().decode('utf-8', errors='ignore').strip()
                    if "battery" in resp or "left_enc" in resp or "right_enc" in resp:
                        self.ser = ser_test
                        self.port = p
                        self.is_connected = True
                        print(f"[Motor] AUTO-DETECTED RRC Lite board on port: {p}")
                        return
                ser_test.close()
            except Exception:
                pass

        # Fallback to simulation mode if none respond
        print("[Motor Warning] RRC Lite controller not detected on any serial port.")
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
