# Hiwonder MentorPi A1 - Non-ROS Autonomous Robot Suite (Raspberry Pi 4)

This repository contains a clean, modular Python codebase to run autonomous navigation, LiDAR safety obstacle avoidance, camera visual lane tracking, and encoder-based velocity PID control on your **Raspberry Pi 4 (4GB)**, completely bypassing ROS/ROS2.

---

## 🚀 How to Install and Run on Raspberry Pi 4

We have included a setup shell script [run_on_pi.sh](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/run_on_pi.sh) to automate the setup process.

### Step 1: Clone the Code on your Pi
SSH into your Raspberry Pi 4 and run:
```bash
git clone https://github.com/Sameergudusabnadaf/hiwonder.git
cd hiwonder/mentorpi_non_ros
```

### Step 2: Make the Script Executable & Run
```bash
# Give executable permission to the script
chmod +x run_on_pi.sh

# Run the setup and start the dashboard
./run_on_pi.sh
```

---

## 🎮 Code Files Overview

*   [main.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/main.py): Robot control center offering system diagnostics, sensor tests, and manual/autonomous mode controls.
*   [config.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/config.py): Configurations, limits, safety margins, and candidate scan ports.
*   [motor.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/motor.py): Chassis drive motor serial command driver with automatic USB port detection.
*   [steering.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/steering.py): Steering angle mapping, safety limits, and calibration values.
*   [encoder.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/encoder.py): Wheel RPM and linear velocity telemetry reader + Speed tracking PID controller.
*   [lidar.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/lidar.py): Dynamic LiDAR port scanner and decoder separating range points into 6 sectors.
*   [camera.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/camera.py): Asynchronous frame reader class.
*   [lane_detection.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/lane_detection.py): HSV line detection, error calculation, and overlay stream drawer.
*   [obstacle_avoidance.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/obstacle_avoidance.py): Danger assessment logic based on sector ranges.
*   [autonomous.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/autonomous.py): Main state-machine linking camera lines, LiDAR safety brakes, and encoder PID loops.
*   [calibration.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/calibration.py): Interactive command line steering center calibration utility.
*   [detect_cameras.py](file:///C:/Users/samee/OneDrive/Desktop/hiwonder/mentorpi_non_ros/detect_cameras.py): Camera index scanner.
