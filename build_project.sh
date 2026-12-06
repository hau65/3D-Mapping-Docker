#!/bin/bash

docker exec -it mobile_robot_sim_container bash -c "
source /opt/ros/foxy/setup.bash
colcon build --symlink-install
source install/setup.bash
sleep 1
"
