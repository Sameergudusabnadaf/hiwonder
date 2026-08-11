# Configuration settings for Hiwonder MentorPi A1 Non-ROS Robot Control

# --- Serial Interfaces ---
# Main RRC Lite controller board port & speed
CHASSIS_SERIAL_PORT = '/dev/ttyAMA0'
CHASSIS_BAUDRATE = 115200

# LiDAR module port & speed
LIDAR_SERIAL_PORT = '/dev/ttyUSB0'
LIDAR_BAUDRATE = 115200

# Candidate ports to scan for auto-detection
CANDIDATE_PORTS = [
    '/dev/ttyUSB0', '/dev/ttyUSB1', '/dev/ttyUSB2',
    '/dev/ttyAMA0', '/dev/ttyAMA1', '/dev/serial0',
    'COM1', 'COM2', 'COM3', 'COM4', 'COM5'
]

# Camera Device Index (OpenCV VideoCapture index)
CAMERA_INDEX = 1
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480

# --- Mechanical Limits & Calibration ---
# Steering Servo Pulse (us) limits. Center is usually 1500us.
STEERING_SERVO_CENTER = 1500  # Will be adjusted by calibration
STEERING_SERVO_LEFT_MAX = 1100  # Physical limit turning left
STEERING_SERVO_RIGHT_MAX = 1900  # Physical limit turning right

# Angular steering limits (degrees)
STEERING_ANGLE_MIN = -30  # Max left angle (deg)
STEERING_ANGLE_MAX = 30   # Max right angle (deg)

# --- Encoder & Physical Dimensions ---
WHEEL_DIAMETER_M = 0.065          # 65mm wheels
WHEEL_BASE_M = 0.160              # Distance between left/right wheels (160mm)
ENCODER_TICKS_PER_REV = 440       # Encoder ticks per motor output revolution
GEAR_RATIO = 1.0                  # Gear ratio between motor and wheel

# --- Speed PID Control ---
PID_KP = 0.8
PID_KI = 0.1
PID_KD = 0.05
MAX_MOTOR_PWM = 100               # Absolute maximum motor command

# --- LiDAR Safety Sector Thresholds (in mm) ---
SAFE_DISTANCE_FRONT = 350.0       # Auto-brake front limit
SAFE_DISTANCE_SIDE = 200.0        # Left/Right obstacle limit
SAFE_DISTANCE_REAR = 200.0        # Back obstacle limit

# --- Camera Lane Tracking ---
# HSV Color filter ranges for yellow/white track line detection
LANE_HSV_LOWER = [0, 0, 200]      # Lower bound for white/yellow line in HSV
LANE_HSV_UPPER = [180, 50, 255]   # Upper bound for white/yellow line in HSV

# Region of interest vertical slice (percentage from bottom, e.g. 0.6 to 1.0)
ROI_START_Y = 0.6
ROI_END_Y = 1.0
