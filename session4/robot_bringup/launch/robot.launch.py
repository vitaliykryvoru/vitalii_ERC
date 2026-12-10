import os

from ament_index_python.packages import get_package_share_path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    # Get robot description package
    description_path = get_package_share_path('robot_description')

    urdf_path = os.path.join(
        description_path,
        'urdf',
        'robot.urdf'
    )

    rviz_config_path = os.path.join(
        description_path,
        'rviz',
        'urdf_config.rviz'
    )

    # Get Gazebo Fortress launch file
    ros_gz_sim_path = get_package_share_path('ros_gz_sim')

    gz_launch_path = os.path.join(
        ros_gz_sim_path,
        'launch',
        'gz_sim.launch.py'
    )

    # Gazebo Fortress empty world
    world_path = (
        '/usr/share/ignition/ignition-gazebo6/worlds/empty.sdf'
    )

    # Process robot URDF using Xacro
    robot_description = ParameterValue(
        Command(['xacro ', urdf_path]),
        value_type=str
    )

    # Start Gazebo Fortress with GUI
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch_path),
        launch_arguments={
            'gz_args': f'-r -v4 {world_path}',
            'on_exit_shutdown': 'true'
        }.items()
    )

    # Publish robot description and TF
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {'robot_description': robot_description}
        ],
        output='screen'
    )

    # Publish movable joint states
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        parameters=[
            {'robot_description': robot_description}
        ],
        output='screen'
    )

    # Start RViz2 with the saved configuration
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen'
    )

    # Spawn URDF model into Gazebo Fortress
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_robot',
        arguments=[
            '-world', 'empty',
            '-file', urdf_path,
            '-name', 'robot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.1'
        ],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz2_node,

        # Wait until Gazebo has initialized before spawning
        TimerAction(
            period=12.0,
            actions=[spawn_robot]
        )
    ])
