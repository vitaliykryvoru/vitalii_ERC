import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node

def generate_launch_description():

    pkg_share = get_package_share_directory('osr_gazebo')
    gz_share = get_package_share_directory('ros_gz_sim')

    world = LaunchConfiguration('world')
    world_file = PathJoinSubstitution([
        pkg_share,
        'worlds',
        world
    ])

    xacro_file = os.path.join(
        pkg_share,
        'urdf',
        'osr_simplified.urdf.xacro'
    )

    robot_description = Command([
        'xacro ',
        xacro_file
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gz_share,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': ['-r ', world_file]
        }.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'default',
            '-topic', 'robot_description',
            '-name', 'rover',
            '-z', '0.15'
        ],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU'
        ],
        parameters=[{
            'use_sim_time': True
        }],
        output='screen'
    )

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    wheel_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'wheel_controller',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    servo_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'servo_controller',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    osr_controller = Node(
        package='osr_gazebo',
        executable='osr_controller',
        output='screen'
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'world',
            default_value='empty.sdf'
        ),

        gazebo,
        robot_state_publisher,
        bridge,
        spawn_robot,

        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_robot,
                on_exit=[joint_state_spawner]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_state_spawner,
                on_exit=[wheel_spawner]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=wheel_spawner,
                on_exit=[servo_spawner]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=servo_spawner,
                on_exit=[osr_controller]
            )
        )
    ])
