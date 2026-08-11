import sys
import os
from motor import MotorController
from steering import SteeringController, CALIBRATION_FILE

def interactive_calibration():
    print("=" * 65)
    print("      HIWONDER MENTORPI A1 - STEERING SERVO CALIBRATION        ")
    print("=" * 65)
    print("This utility aligns the front wheels straight ahead.")
    print("Make sure the robot's front wheels are elevated off the ground.")
    
    motor_ctrl = MotorController()
    steering = SteeringController(motor_ctrl)
    
    current_offset = steering.center_offset
    print(f"\nLoaded Initial Offset: {current_offset} us")
    
    # Position servo at target center
    steering.set_steering_angle(0)

    print("\nCalibration controls:")
    print("  [A] : Adjust offset Left (-10 us)")
    print("  [D] : Adjust offset Right (+10 us)")
    print("  [S] : Save and Exit")
    print("  [Q] : Quit without Saving\n")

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
            print(f"\rCurrent Center Offset: {current_offset} us (Updating servo center...)   ", end="")
            steering.save_calibration(current_offset)
            steering.set_steering_angle(0)
            
            char = getch().upper()
            if char == 'A':
                current_offset -= 10
            elif char == 'D':
                current_offset += 10
            elif char == 'S':
                steering.save_calibration(current_offset)
                print(f"\nSuccessfully calibrated! Offset saved to: {CALIBRATION_FILE}")
                break
            elif char == 'Q':
                print("\nCalibration cancelled. Exiting.")
                break
                
    except ImportError:
        # Fallback command line menu for Windows/IDE testing
        while True:
            print(f"Current Center Offset: {current_offset} us")
            cmd = input("Command (a/d/s/q): ").strip().lower()
            if cmd == 'a':
                current_offset -= 10
            elif cmd == 'd':
                current_offset += 10
            elif cmd == 's':
                steering.save_calibration(current_offset)
                print("Calibrated offset saved.")
                break
            elif cmd == 'q':
                break
            
            steering.save_calibration(current_offset)
            steering.set_steering_angle(0)
            
    finally:
        steering.close()
        motor_ctrl.close()

if __name__ == "__main__":
    interactive_calibration()
