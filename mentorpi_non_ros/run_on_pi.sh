#!/bin/bash
# Auto-setup and execution script for Hiwonder MentorPi A1 on Raspberry Pi 4 (Without ROS)

echo "=========================================================="
echo "   MentorPi A1 Non-ROS Robot setup & Run Script (Pi 4)    "
echo "=========================================================="

# 1. Stop background ROS services to free up ports
echo -e "\n[Step 1] Disabling background ROS/ROS2 services..."
if [ -f ~/.stop_ros.sh ]; then
    bash ~/.stop_ros.sh
else
    echo "Stop ROS script not found in home directory. Stopping systemd service if active..."
    sudo systemctl stop ros_app.service 2>/dev/null || true
fi

# 2. Add current user to dialout group for serial permissions
echo -e "\n[Step 2] Setting dialout serial permissions..."
if ! groups $USER | grep &>/dev/null '\bdialout\b'; then
    echo "Adding $USER to the dialout group..."
    sudo usermod -a -G dialout $USER
    echo "--> WARNING: You must log out and back in (or reboot the Pi) for group permissions to take effect!"
else
    echo "--> Current user already belongs to dialout group."
fi

# 3. Install Python requirements
echo -e "\n[Step 3] Installing Python library dependencies..."
pip3 install -r requirements.txt

# 4. Start the robot dashboard
echo -e "\n[Step 4] Launching Autonomous Robot Dashboard..."
python3 main.py
