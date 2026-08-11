#!/usr/bin/env python3
"""
Hiwonder MentorPi A1 - Non-ROS Autonomous Robot Development Platform
Unified CLI Dashboard, Tests Runner, and Teleoperation Mode.
"""

import sys
import time
import cv2

from config import CHASSIS_SERIAL_PORT, LIDAR_SERIAL_PORT
from motor import MotorController
from steering import SteeringController
from encoder import EncoderTracker
from camera import ThreadedCamera
from lidar import LidarScanner
from lane_detection import LaneDetector
from obstacle_avoidance import ObstacleAvoidanceManager
from autonomous import AutonomousDrivingSystem
from calibration import interactive_calibration

def print_dashboard_banner():
    print("=" * 70)
    print("        MENTORPI A1 - NON-ROS AUTONOMOUS SYSTEM DASHBOARD        ")
    print("=" * 70)

def system_diagnostic_check():
    """Performs checking on serial links, camera stream, and LiDAR feedback."""
    print("\n[Diagnostic] Initiating Hardware Connection Diagnostics...")
    
    # 1. RRC Lite Board
    motor = MotorController()
    if motor.is_connected:
        print(f" -> [OK] Motor Controller serial connection open on: {motor.port}")
        motor.close()
    else:
        print(" -> [FAIL] Motor Controller offline. Check wiring at " + CHASSIS_SERIAL_PORT)

    # 2. Camera V4L2 Device
    cam = ThreadedCamera()
    if cam.start():
        print(f" -> [OK] Camera module initialized on index: {cam.camera_idx}")
        cam.stop()
    else:
        print(" -> [FAIL] Camera stream offline. Verify USB connection.")

    # 3. LiDAR Serial Link
    lidar = LidarScanner()
    if lidar.start():
        print(f" -> [OK] LiDAR Scanner connected on: {lidar.port} at {lidar.baudrate} baud")
        lidar.stop()
    else:
        print(" -> [FAIL] LiDAR offline. Check USB-to-UART module at " + LIDAR_SERIAL_PORT)

    print("[Diagnostic] Checks finished.\n")

def component_test_suite():
    print("\n--- Component Test Selection ---")
    print("  [1] Camera Stream Feed Test")
    print("  [2] LiDAR 6-Sector Distance Scan Test")
    print("  [3] Encoder Telemetry Output Test")
    print("  [4] Drive Motor Direction test")
    print("  [5] Steering Servo Range Sweeping Test")
    print("  [B] Back to Main Menu")
    
    choice = input("\nEnter Option: ").strip().lower()
    
    if choice == '1':
        print("[Test] Opening threaded camera view. Press 'q' to stop.")
        cam = ThreadedCamera()
        if cam.start():
            try:
                while True:
                    frame = cam.get_frame()
                    if frame is not None:
                        cv2.imshow("Camera Live Test Feed", frame)
                        if cv2.waitKey(1) & 0xFF == ord('q'):
                            break
            finally:
                cam.stop()
                cv2.destroyAllWindows()
                
    elif choice == '2':
        print("[Test] Starting 360° LiDAR Scan data read. Press Ctrl+C to stop.")
        lidar = LidarScanner()
        if lidar.start():
            try:
                while True:
                    time.sleep(0.5)
                    dists = lidar.get_sector_distances()
                    print(f"Front: {dists['front']:.0f}mm | L: {dists['left']:.0f}mm | R: {dists['right']:.0f}mm | Rear: {dists['rear']:.0f}mm")
            except KeyboardInterrupt:
                pass
            finally:
                lidar.stop()
                
    elif choice == '3':
        print("[Test] Polling Encoder pulse counts. Turn the wheels manually. Press Ctrl+C to stop.")
        motor = MotorController()
        encoders = EncoderTracker(motor)
        encoders.start()
        try:
            while True:
                time.sleep(0.5)
                data = encoders.get_speed_telemetry()
                print(f"RPM - Left: {data['left_rpm']:.1f} | Right: {data['right_rpm']:.1f} | Speed: {data['left_mps']:.2f} m/s | Travelled: {data['left_dist']:.2f}m")
        except KeyboardInterrupt:
            pass
        finally:
            encoders.stop()
            motor.close()
            
    elif choice == '4':
        print("[Test] Running DC Drive Motors. Make sure wheels are elevated!")
        motor = MotorController()
        try:
            print(" -> Forward...")
            motor.drive_motors(30, 30)
            time.sleep(1.5)
            print(" -> Reverse...")
            motor.drive_motors(-30, -30)
            time.sleep(1.5)
            motor.stop()
        finally:
            motor.close()
            
    elif choice == '5':
        print("[Test] Sweeping Steering Servo range. Checking mechanical alignment.")
        motor = MotorController()
        steer = SteeringController(motor)
        try:
            print(" -> Centering...")
            steer.set_steering_angle(0)
            time.sleep(1.0)
            print(" -> Steering Left (-25 deg)...")
            steer.set_steering_angle(-25)
            time.sleep(1.5)
            print(" -> Steering Right (+25 deg)...")
            steer.set_steering_angle(25)
            time.sleep(1.5)
            steer.center_wheels()
        finally:
            steer.close()
            motor.close()

def manual_control_mode():
    """Manual drive mode via keyboard WASD teleop control."""
    print("\n--- Manual Teleoperation Driving Mode ---")
    print("Make sure wheels are on clear ground.")
    print("Controls:")
    print("  [W] : Drive Forward     [S] : Reverse Drive")
    print("  [A] : Steer Left        [D] : Steer Right")
    print("  [SPACE] : Hard Brake / Stop")
    print("  [Q] : Return to main menu\n")

    motor = MotorController()
    steer = SteeringController(motor)
    speed = 0
    angle = 0

    try:
        import sys, tty, termios
        def getch():
            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)
            try:
                tty.setraw(sys.stdin.fileno())
                ch = sys.stdin.read(1)
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
            return ch

        while True:
            char = getch().lower()
            if char == 'w':
                speed = min(100, speed + 10)
            elif char == 's':
                speed = max(-100, speed - 10)
            elif char == 'a':
                angle = max(-30, angle - 5)
            elif char == 'd':
                angle = min(30, angle + 5)
            elif char == ' ':
                speed = 0
                angle = 0
            elif char == 'q':
                break

            print(f"\rSpeed: {speed}% | Steering Angle: {angle}°      ", end="")
            steer.set_steering_angle(angle)
            motor.drive_motors(speed, speed, angle)

    except ImportError:
        print("[Notice] Using fallback text entry teleop (w/a/s/d/space/q):")
        while True:
            cmd = input("Control command: ").strip().lower()
            if cmd == 'w': motor.drive_motors(30, 30)
            elif cmd == 's': motor.drive_motors(-30, -30)
            elif cmd == 'a': steer.set_steering_angle(-20)
            elif cmd == 'd': steer.set_steering_angle(20)
            elif cmd == 'space': motor.stop()
            elif cmd == 'q': break
            time.sleep(0.1)

    motor.stop()
    steer.center_wheels()
    motor.close()

def main():
    while True:
        print_dashboard_banner()
        print("  [1] Run Full Connection Diagnostic Check")
        print("  [2] Interactive Steering Servo Calibration")
        print("  [3] Individual Sensor & Actuator Test Suite")
        print("  [4] Manual Keyboard Driving Mode (WASD)")
        print("  [5] Integrated Autonomous driving Mode (Lane follow + LiDAR obstacle avoidance)")
        print("  [6] Exit Application")
        
        choice = input("\nSelect Option (1-6): ").strip()
        
        if choice == '1':
            system_diagnostic_check()
        elif choice == '2':
            interactive_calibration()
        elif choice == '3':
            component_test_suite()
        elif choice == '4':
            manual_control_mode()
        elif choice == '5':
            print("\n[Autonomous] Starting autonomous state-machine. Close GUI window or press Ctrl+C to halt.")
            auto = AutonomousDrivingSystem()
            try:
                auto.start()
                while True:
                    time.sleep(1)
            except KeyboardInterrupt:
                pass
            finally:
                auto.stop()
        elif choice == '6':
            print("Shutting down dashboard. Goodbye!")
            break
        else:
            print("Invalid input. Select again.")

if __name__ == "__main__":
    main()
