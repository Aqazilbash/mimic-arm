# Mimic Arm
### Computational Introduction to Robotics Final, Fall 2026
### Alexander Qazilbash, Liam Brennan, Maddy Fahey, Ophelia Lonzo, Pepper Wang

## Overview

Through this project, a person can use their own hand movement to teleoperate a robot arm. For more information, visit the project website at https://aqazilbash.github.io/mimic-arm/

## How to Use

Once the program is running, hold up a single hand in front of the RealSense camera, starting around 2 feet away. The hand should be detected, and the robot will react accordingly. While the program is running, try to keep your palm parallel with the camera, to ensure the hand can be detected. 

Moving your hand slowly, you should see the arm copy your movements. To close the robot’s end effector, close your hand, and vice versa to open it again. Your hand must remain in the camera’s frame for the arm to copy movements. Keep in mind the RealSense camera’s accuracy drops off significantly at distances closer than 0.3 meters or farther than 3 meters.

Note that if other hands are in frame, either your opposite hand or another person’s, the camera may detect this one instead, and change the robot’s position.

## Requirements

Laptop
WidowX-200 Robot Arm
RealSense D435 Camera with USB 3.0 connection
Camera Mount
Software Requirements: See requirements.txt

## Code Setup

### One Time Setup

### laptop
curl -fsSL https://get.docker.com | sudo sh
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6014", ENV{ID_MM_DEVICE_IGNORE}="1", ATTR{device/latency_timer}="1", SYMLINK+="ttyDXL"' | sudo tee /etc/udev/rules.d/99-interbotix-udev.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo apt install ros-jazzy-realsense2-camera ros-jazzy-cv-bridge
grep -q ROS_DOMAIN_ID ~/.bashrc || echo 'export ROS_DOMAIN_ID=18' >> ~/.bashrc
source ~/.bashrc

### laptop: venv
cd ~/ros2_ws/src/mimic-arm
python3 -m venv --system-site-packages realsense_env
touch realsense_env/COLCON_IGNORE
source realsense_env/bin/activate
pip install "numpy<2" mediapipe pyrealsense2
pip install "numpy<2"
deactivate

### laptop: build
cd ~/ros2_ws
rm -rf build/mimic_arm install/mimic_arm
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select mimic_arm

### laptop: create container (arm plugged in and on)
xhost +local:docker
sudo docker run -it --net=host --env="DISPLAY=$DISPLAY" --env="QT_X11_NO_MITSHM=1" --env="ROS_DOMAIN_ID=18" --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" --device=/dev/ttyDXL --name interbotix osrf/ros:humble-desktop

### container
echo 'export ROS_DOMAIN_ID=18' >> /root/.bashrc
apt-get update && apt-get install -y curl sudo
cd ~
curl -sSL https://raw.githubusercontent.com/Interbotix/interbotix_ros_manipulators/main/interbotix_ros_xsarms/install/amd64/xsarm_amd64_install.sh -o xsarm_amd64_install.sh
chmod +x xsarm_amd64_install.sh
./xsarm_amd64_install.sh -d humble        # answer n, n, y
apt-get clean && rm -rf /var/lib/apt/lists/*

### laptop: copy files in
sudo docker cp arm_controller_node.py interbotix:/root/
sudo docker cp keyboard_teleop.py interbotix:/root/
sudo docker cp ~/ros2_ws/src/mimic-arm/config/params.yaml interbotix:/root/params.yaml
sudo docker exec interbotix sed -i "s/wx200/wx250s/g" /root/arm_controller_node.py /root/keyboard_teleop.py


### ===== EVERY SESSION =====

### laptop
sudo docker restart interbotix

### terminal 1 (laptop): camera
source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true

### terminal 2 (laptop): hand tracker
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH=HOME/ros2ws/src/mimic-arm/realsenseenv/lib/python3.12/site-packages:PYTHONPATH
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 run mimic_arm hand_tracker --ros-args --params-file ~/ros2_ws/src/mimic-arm/config/params.yaml


### terminal 3 (container): arm driver
xhost +local:docker
sudo docker start interbotix 
sudo docker exec -it interbotix bash
source /opt/ros/humble/setup.bash
source ~/interbotix_ws/install/setup.bash
ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=wx250s

### terminal 4 (container): arm controller
sudo docker exec -it interbotix bash
source /opt/ros/humble/setup.bash
source ~/interbotix_ws/install/setup.bash
python3 /root/arm_controller_node.py --ros-args --params-file /root/params.yaml
