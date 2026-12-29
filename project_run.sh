#!/bin/bash

echo "1. SLAM"
echo "2. Navigation"
echo "3. 3D Mapping"
echo "4. 3D Exploring"
read choice

case $choice in
    1)
        LAUNCH_FILE="sim_slam_v2.launch.py"
        ;;
    2)
        LAUNCH_FILE="sim_nav_v2.launch.py"
        ;;
    3)
        LAUNCH_FILE="sim_3d_mapping.launch.py"
        ;;
    4) 
    	LAUNCH_FILE="sim_explore_3d.launch.py"
    	;;
    *)
    	echo "wanker"
    	sleep 1
    	exit 1
    	;;
esac
docker exec -it mobile_robot_sim_container bash -c "
source /opt/ros/foxy/setup.bash
source install/setup.bash
ros2 launch mobile_robot $LAUNCH_FILE
"
