#!/usr/bin/env bash
# AIR-Agent Phase 0 install script
# Run this with: bash ~/air_agent_ws/phase0_install.sh
# Will prompt for sudo password once at the top.
set -e

echo "=== Phase 0 install: ROS2 Humble + Gazebo + deps ==="
echo "This will run several sudo apt commands. Enter your password if prompted."
sudo -v   # cache sudo credentials

# Step 0.1 — apt update
echo ">> apt update"
sudo apt-get update -y

# Step 0.2 — ROS2 Humble
if [ ! -d /opt/ros/humble ]; then
    echo ">> Adding ROS2 apt source"
    sudo apt-get install -y software-properties-common curl gnupg lsb-release
    sudo add-apt-repository universe -y
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt-get update -y

    echo ">> Installing ROS2 Humble desktop + dev tools"
    sudo apt-get install -y \
        ros-humble-desktop \
        python3-colcon-common-extensions \
        python3-rosdep \
        python3-argcomplete \
        ros-dev-tools
else
    echo ">> ROS2 Humble already installed at /opt/ros/humble"
fi

# Step 0.3 — Gazebo + ROS2 packages
echo ">> Installing Gazebo Classic + ROS2 sim/nav packages"
sudo apt-get install -y \
    gazebo \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-joint-state-publisher-gui \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-nav2-bringup \
    ros-humble-nav2-map-server \
    ros-humble-nav2-lifecycle-manager \
    ros-humble-slam-toolbox \
    ros-humble-teleop-twist-keyboard \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-vision-msgs

# Step 0.4 — Python deps for the system Python 3.10 (where ROS2 lives)
echo ">> Installing Python deps via /usr/bin/pip3 (system Python 3.10)"
/usr/bin/python3 -m pip install --user \
    ultralytics \
    opencv-python-headless \
    numpy \
    requests \
    ollama

# Step 0.8 — rosdep init
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    echo ">> rosdep init"
    sudo rosdep init || true
fi
echo ">> rosdep update (as user)"
rosdep update || true

echo ""
echo "=== Phase 0 install complete ==="
echo "Open a NEW terminal and verify:"
echo "  ros2 --version"
echo "  gazebo --version"
