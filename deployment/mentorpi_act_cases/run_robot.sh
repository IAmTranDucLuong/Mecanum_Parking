#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
cd /home/ubuntu/mentorpi_parking_project/mentorpi_act_cases
exec /usr/bin/python3 robot_act.py "$@"
