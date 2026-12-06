#!/bin/bash

docker exec -it mobile_robot_sim_container bash -c "
source /opt/ros/foxy/setup.bash &&
source install/setup.bash &&
ros2 run mobile_robot robot_teleop.py
"
