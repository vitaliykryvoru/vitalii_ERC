# vitalii_ERC

- **Vitalii**
- **ERC**
- **robot**
  
```
.
├── README.md
├── robot_description
│   ├── CMakeLists.txt
│   ├── launch
│   │   └── display.launch.py
│   ├── package.xml
│   ├── rviz
│   │   └── urdf_config.rviz
│   └── urdf
│       └── robot.urdf
├── session1
│   ├── robot_startup.sh
│   └── team_info.txt
├── session2
│   ├── robot_rviz.sh
│   └── robot.urdf
├── session3
│   ├── launch
│   │   └── display.launch.py
│   ├── robot_arcade
│   │   ├── assets
│   │   │   └── upc_logo.png
│   │   ├── constants.py
│   │   ├── game.py
│   │   ├── __init__.py
│   │   ├── __pycache__
│   │   │   ├── constants.cpython-310.pyc
│   │   │   ├── game.cpython-310.pyc
│   │   │   ├── __init__.cpython-310.pyc
│   │   │   └── sensors.cpython-310.pyc
│   │   └── sensors.py
│   ├── robot_brain.py
│   └── urdf
├── session4
│   ├── Dockerfile
│   ├── enter_container.sh
│   ├── robot_bringup
│   │   ├── CMakeLists.txt
│   │   ├── launch
│   │   │   ├── __pycache__
│   │   │   │   └── robot.launch.cpython-310.pyc
│   │   │   └── robot.launch.py
│   │   ├── package.xml
│   │   └── worlds
│   │       ├── maze_1.world
│   │       ├── maze_2.world
│   │       └── maze_3.world
│   └── start_container.sh
├── session5
│   ├── robot_brain.py
│   ├── robot_control
│   │   ├── package.xml
│   │   ├── resource
│   │   │   └── robot_control
│   │   ├── robot_control
│   │   │   ├── __init__.py
│   │   │   └── robot_brain.py
│   │   ├── setup.cfg
│   │   ├── setup.py
│   │   └── test
│   │       ├── test_copyright.py
│   │       ├── test_flake8.py
│   │       └── test_pep257.py
│   └── robot_run_ros
│       ├── launch
│       │   └── robot_run.launch.py
│       ├── NOTICE.txt
│       ├── package.xml
│       ├── resource
│       │   └── robot_run_ros
│       ├── robot_arcade
│       │   ├── assets
│       │   │   └── upc_logo.png
│       │   ├── constants.py
│       │   ├── game.py
│       │   ├── __init__.py
│       │   └── sensors.py
│       ├── robot_run_ros
│       │   ├── __init__.py
│       │   └── robot_run_node.py
│       ├── setup.cfg
│       └── setup.py
└── session6
    └── robot_perception
        ├── package.xml
        ├── resource
        │   └── robot_perception
        ├── robot_perception
        │   ├── __init__.py
        │   ├── __pycache__
        │   │   ├── __init__.cpython-310.pyc
        │   │   └── sensor_monitor.cpython-310.pyc
        │   └── sensor_monitor.py
        ├── setup.cfg
        ├── setup.py
        └── test
            ├── test_copyright.py
            ├── test_flake8.py
            └── test_pep257.py


```



# Session 1 - Get Familiar with the Tools 
Overview

First session was mostly terminal stuff. I made the workspace and played around with the basic commands (ls, cd, mkdir, cp, mv, rm...). Then I wrote robot_startup.sh, a Bash script that prints a welcome message, the content of team_info.txt, the path of the script and the files in session1.  After that I creat the private GitHub repo.
How to Run

From the root of the repo:

cd session1
chmod +x robot_startup.sh
./robot_startup.sh

# Session 2 - Shape Your Robot in Simulation
Here I built the robot in URDF (robot.urdf). It's a differential drive robot: a box for the chassis (base_link), two cylinder wheels with continuous joints and a small sphere as caster wheel with a fixed joint. There's also an empty base_footprint link connected with base_joint so the wheels touch the ground and don't go underneath it. Chassis has one color and wheels have another one. I check everything in RViz2 while building it. The script robot_rviz.sh opens it for us so we don't need to type the long command every time.

How to Run

From the root of the repo:

bash
cd session2
chmod +x robot_rviz.sh
./robot_rviz.sh

It's the same as running this by hand:

bash
cd session2
ros2 launch urdf_tutorial display.launch.py model:=$(pwd)/robot.urdf

If the wheels look like they are underground, change Fixed Frame in RViz2 to base_footprint.

# Session 3 - Build the Foundations of Your Robot

Overview

This one had two parts. In the first one we wrote the Python brain of the robot, robot_brain.py, for the Robot Run game. It reads the three sensors (left, front, right) from scan.ranges, prints them, and decides what to do: go forward if the front is free, otherwise turn to the side that has more space, and stop if there is nowhere safe to go. Every decision gets printed as DECISION: ....

In the second part we made the ROS 2 package robot_description with the URDF from session 2 inside (urdf/robot.urdf). The launch file launch/display.launch.py starts robot_state_publisher, joint_state_publisher_gui and RViz2. The RViz2 setup is saved in the rviz folder (urdf_config.rviz) so it opens with the robot already visible and we don't need to configure it every time.

How to Run

Robot Run (T = test mode, G = game mode, Space = new test or start, R = reset, Esc = exit). It has to be run from inside session3, because that's where robot_arcade is:

bash
cd session3
python3 robot_brain.py

Robot in RViz2. The colcon build must be done from the workspace folder (the one that has src inside, not src itself), and the repo has to be inside src. Build again if you change something in the package:

bash
cd ~/ir_ws
colcon build
source install/setup.bash
ros2 launch robot_description display.launch.py

# Session 4 - Bring Your Robot to Life
GOAL
The goal of this session was to prepare the robot for physics-based simulation. I added mass, inertia and collision properties to the URDF, launched the robot in Gazebo Fortress and set up differential-drive control through ROS 2.
PROBLEM AND SOLUTION
The course environment was prepared for AMD64, but my computer uses ARM64 (aarch64). The original Docker image did not run and returned an exec format error. I changed the Docker base image to the ARM64-compatible ros:humble image and used Gazebo Fortress with ros_gz instead of the Gazebo Classic setup from the instructions.
TO OPEN FILES
nano ~/ir_ws/src/vitalii_ERC/session4/Dockerfile
nano ~/ir_ws/src/vitalii_ERC/robot_description/urdf/robot.urdf
nano ~/ir_ws/src/vitalii_ERC/session4/robot_bringup/launch/robot.launch.py
nano ~/ir_ws/src/vitalii_ERC/session4/robot_bringup/CMakeLists.txt
TO RUN THE SIMULATION
TERMINAL 1 (Ubuntu host - start the container)



cd ~/ir_ws/src/vitalii_ERC/session4
./start_container.sh
TERMINAL 2 (inside Docker - build and launch Gazebo + RViz)



source /opt/ros/humble/setup.bash
cd ~/ir_ws
colcon build --packages-select robot_description robot_bringup --symlink-install
source install/setup.bash
ros2 launch robot_bringup robot.launch.py
TERMINAL 3 (inside Docker - cmd_vel bridge)



source /opt/ros/humble/setup.bash
source ~/ir_ws/install/setup.bash
ros2 run ros_gz_bridge parameter_bridge \
'/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist'
TERMINAL 4 (inside Docker - keyboard control)



source /opt/ros/humble/setup.bash
source ~/ir_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
--ros-args -r cmd_vel:=/cmd_vel
To open another Docker terminal from Ubuntu, use:
cd ~/ir_ws/src/vitalii_ERC/session4
./enter_container.sh
# Session 5 - Connect the Mind of Your Robot
The goal of this session was to organize the robot's decision logic in a Python RobotBrain class and then turn it into a ROS 2 node. The brain receives sensor data on /scan, decides how the robot should move and publishes velocity commands on /cmd_vel.
PROBLEM AND SOLUTION
My computer uses ARM64, while the original course environment was prepared for AMD64. I continued using the ARM64-compatible Docker image prepared in Session 4. Robot Run also stopped at first because Pygame was missing, so I added python3-pygame to the Dockerfile and rebuilt the image.
TO OPEN FILES
nano ~/ir_ws/src/vitalii_ERC/session5/robot_brain.py
nano ~/ir_ws/src/vitalii_ERC/session5/robot_control/robot_control/robot_brain.py
nano ~/ir_ws/src/vitalii_ERC/session5/robot_control/setup.py
nano ~/ir_ws/src/vitalii_ERC/session4/Dockerfile
PART 1 - PYTHON ROBOT BRAIN
TERMINAL 1 (Ubuntu host - run the class-based controller)



cd ~/ir_ws/src/vitalii_ERC/session5
export PYTHONPATH="$HOME/ir_ws/src/vitalii_ERC/session3:$PYTHONPATH"
python3 robot_brain.py
Use Test mode and press Space. Press G to enter Game mode.
PART 2 - ROS 2 ROBOT RUN
TERMINAL 1 (inside Docker - launch Robot Run)



source /opt/ros/humble/setup.bash
source ~/ir_ws/install/setup.bash
ros2 launch robot_run_ros robot_run.launch.py
TERMINAL 2 (inside Docker - run RobotBrain)



source /opt/ros/humble/setup.bash
source ~/ir_ws/install/setup.bash
ros2 run robot_control robot_brain
TERMINAL 3 (inside Docker - inspect ROS 2)



source /opt/ros/humble/setup.bash
source ~/ir_ws/install/setup.bash
ros2 node list
ros2 topic list
ros2 topic info /scan --verbose
ros2 topic info /cmd_vel --verbose
BUILD THE ROS 2 PACKAGES
Run this inside the Docker container after changing the ROS 2 package:
source /opt/ros/humble/setup.bash
cd ~/ir_ws
colcon build --packages-select robot_run_ros robot_control --symlink-install
source install/setup.bash
To start the container from Ubuntu, use ./start_container.sh once. Open additional container terminals with ./enter_container.sh from ~/ir_ws/src/vitalii_ERC/session4.
# Session 6 - Bring Intelligence to Your Robot


TO UPDATE THE CODE
vitalii_jpl@servervitalii:~/ir_ws/src/vitalii_ERC/session4$ ./start_container.sh

student@2abaf1dea0c0:~/ir_ws$ source /opt/ros/humble/setup.bash 
			      colcon build
			      source install/setup.bash
			           
			      

>>> TERMINAL 1 (gazebo + rviz)		

~/ir_ws/src/vitalii_ERC/session4$ ./start_container.sh

source /opt/ros/humble/setup.bash

source ~/ir_ws/install/setup.bash
	
ros2 launch robot_bringup robot.launch.py



>>> TERMINAL 2 (cmd_vel)

./enter_container.sh

source /opt/ros/humble/setup.bash

source ~/ir_ws/install/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
'/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist'



>>> TERMINAL 3 (teleop_twist_keyboard)

./enter_container.sh

source /opt/ros/humble/setup.bash

source ~/ir_ws/install/setup.bash

ros2 run teleop_twist_keyboard teleop_twist_keyboard \
--ros-args -r cmd_vel:=/cmd_vel	



>>> TERMINAL 4 (lidar)

./enter_container.sh

source /opt/ros/humble/setup.bash

source ~/ir_ws/install/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
'/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan' \
--ros-args -p override_frame_id:=lidar_link


>>> TERMINAL 5 (perception)

./enter_container.sh

source /opt/ros/humble/setup.bash

cd ~/ir_ws

source install/setup.bash

ros2 run robot_perception sensor_monitor
# Project
not defined yet
