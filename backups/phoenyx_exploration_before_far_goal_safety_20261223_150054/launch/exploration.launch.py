import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    exploration_dir = get_package_share_directory('phoenyx_exploration')
    slam_dir = get_package_share_directory('slam_toolbox')
    nav2_dir = get_package_share_directory('nav2_bringup')
    bringup_dir = get_package_share_directory('phoenyx_i_bringup')

    slam_params = os.path.join(
        bringup_dir, 'config', 'mapper_params_online_async.yaml'
    )

    nav2_params = os.path.join(
        exploration_dir, 'config', 'nav2_exploration_params.yaml'
    )

    exploration_params = os.path.join(
        exploration_dir, 'config', 'exploration.yaml'
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_dir, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'slam_params_file': slam_params,
        }.items()
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'autostart': 'true',
            'params_file': nav2_params,
            'use_composition': 'False',
        }.items()
    )

    exploration_manager = Node(
        package='phoenyx_exploration',
        executable='exploration_manager',
        name='exploration_manager',
        output='screen',
        parameters=[exploration_params],
    )

    return LaunchDescription([
        slam,
        navigation,
        exploration_manager,
    ])
