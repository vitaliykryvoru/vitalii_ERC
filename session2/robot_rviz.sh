#!/bin/bash
source /opt/ros/humble/setup.bash
echo "run URDF model of robot to the rviz2"
echo "==== ros2 launch urdf_tutorial display.launch.py model:=$(pwd)/robot.urdf ===="
ros2 launch urdf_tutorial display.launch.py model:=$(pwd)/robot.urdf