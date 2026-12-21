"""Launch file for the Phoenyx-I simulation using Gazebo Fortress."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

import xacro


def generate_launch_description():

    # ---------------------------------------------------------
    # TODO 1: Declare the world argument.
    # ---------------------------------------------------------

    world_arg = DeclareLaunchArgument(
        "world_path",
        default_value="maze_1.world",
        description="Select the Gazebo world file",
    )

    # ---------------------------------------------------------
    # TODO 2: Construct the selected world path.
    # ---------------------------------------------------------

    world_file = PathJoinSubstitution([
        get_package_share_directory("phoenyx_i_bringup"),
        "worlds",
        LaunchConfiguration("world_path"),
    ])

    # ---------------------------------------------------------
    # TODO 3: Start Gazebo Fortress with the selected world.
    # ---------------------------------------------------------

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch",
                "gz_sim.launch.py",
            )
        ),
        launch_arguments={
            "gz_args": ["-r -v 4 ", world_file],
        }.items(),
    )

    # Load the Phoenyx-I robot description.

    osr_package_path = get_package_share_directory("osr_gazebo")

    xacro_file = os.path.join(
        osr_package_path,
        "urdf",
        "osr_simplified.urdf.xacro",
    )

    xacro_document = xacro.parse(open(xacro_file))
    xacro.process_doc(xacro_document)

    robot_description = {
        "robot_description": xacro_document.toxml()
    }

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": True},
        ],
    )

    # Spawn Phoenyx-I in Gazebo Fortress.

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "phoenyx_i",
            "-z",
            "0.15",
        ],
        output="screen",
    )

    # Bridge Gazebo simulation time and LiDAR data to ROS 2.

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
            "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",
            "/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU",
        ],
        output="screen",
    )

    # Start the rover controller node.

    controller_node = Node(
        package="osr_gazebo",
        executable="osr_controller",
        output="screen",
        parameters=[
            {"use_sim_time": True},
        ],
    )

       # Activate ROS 2 controllers after spawning the robot.

    controller_spawner = Node(
    package="controller_manager",
    executable="spawner",
    arguments=[
        "--controller-manager", "/controller_manager",
        "--controller-manager-timeout", "60",
        "--switch-timeout", "60",
        "joint_state_broadcaster",
        "wheel_controller",
        "servo_controller",
    ],
    output="screen",
    )

    load_controllers_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[controller_spawner],
        )
    )

    start_controller_after_spawners = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=controller_spawner,
            on_exit=[controller_node],
        )
    ) 

    # ---------------------------------------------------------
    # TODO 4: Construct the RViz configuration path.
    # --------------------------------------------------------

    rviz_config = os.path.join(
        get_package_share_directory("phoenyx_i_bringup"),
        "rviz",
        "phoenyx_i.rviz",
    )

    # ---------------------------------------------------------
    # TODO 5: Start RViz2 with the saved configuration.
    # ---------------------------------------------------------

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        parameters=[
            {"use_sim_time": True},
        ],
        output="screen",
    )

    # ---------------------------------------------------------
    # TODO 6 and TODO 7: Add the launch actions.
    # ---------------------------------------------------------

    return LaunchDescription([
    world_arg,
    gazebo,
    robot_state_publisher,
    spawn_entity,
    bridge,
    load_controllers_after_spawn,
    start_controller_after_spawners,
    rviz_node,
])
