#!/bin/bash
docker exec -it mobile_robot_sim_container bash -c "
source /opt/ros/foxy/setup.bash 
source install/setup.bash
exec bash
"
