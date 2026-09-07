#!/bin/bash
set -e

sleep 25

export ROS_DOMAIN_ID=15
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml
export PALLAS_ARM_MODE=single

source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash

PYTHON_SITE_PACKAGES=$(python3 -c "import site; print(site.getsitepackages()[0])")
export PYTHONPATH=/usr/local/lib:${PYTHON_SITE_PACKAGES}:${PYTHONPATH:-}

exec /usr/bin/flock -n /home/aidlux/.pallas_arm_sdk.lock \
    python3 /home/aidlux/dual_arm_motion_actions.py
