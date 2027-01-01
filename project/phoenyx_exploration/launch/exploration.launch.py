#!/usr/bin/env python3

"""Запуск SLAM, Nav2 та єдиного вузла Exploration Manager для Phoenyx-I."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Знаходимо каталоги встановлених пакетів, з яких беремо launch-файли та конфігурації.
    exploration_dir = get_package_share_directory('phoenyx_exploration')
    bringup_dir = get_package_share_directory('phoenyx_i_bringup')
    slam_dir = get_package_share_directory('slam_toolbox')

    # Формуємо стандартні шляхи до трьох конфігураційних файлів.
    default_slam_params = os.path.join(
        bringup_dir, 'config', 'mapper_params_online_async.yaml'
    )
    default_nav2_params = os.path.join(
        exploration_dir, 'config', 'nav2_exploration_params.yaml'
    )
    default_exploration_params = os.path.join(
        exploration_dir, 'config', 'exploration.yaml'
    )

    # Дозволяємо змінювати шляхи та параметри без редагування цього launch-файлу.
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    slam_params_file = LaunchConfiguration('slam_params_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    exploration_params_file = LaunchConfiguration('exploration_params_file')

    # Запускаємо SLAM Toolbox в асинхронному режимі без використання збереженої карти.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_dir, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
        }.items(),
    )

    # Запускаємо Nav2 через наявний launch-файл із цією конфігурацією параметрів.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                exploration_dir,
                'launch',
                'navigation_launch_guarded.launch.py',
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': nav2_params_file,
            'use_composition': 'False',
        }.items(),
    )

    # Запускаємо єдиний вузол логіки дослідження; старий boundary_velocity_guard не запускаємо.
    exploration_manager = Node(
        package='phoenyx_exploration',
        executable='exploration_manager',
        name='exploration_manager',
        output='screen',
        parameters=[
            exploration_params_file,
            {'use_sim_time': use_sim_time},
        ],
        respawn=False,
    )

    # Оголошуємо параметри запуску з відповідними значеннями за замовчуванням.
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Використовувати час симуляції Gazebo.',
    )
    declare_autostart = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Автоматично активувати lifecycle-вузли Nav2.',
    )
    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file',
        default_value=default_slam_params,
        description='Шлях до параметрів SLAM Toolbox.',
    )
    declare_nav2_params = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=default_nav2_params,
        description='Шлях до параметрів Nav2.',
    )
    declare_exploration_params = DeclareLaunchArgument(
        'exploration_params_file',
        default_value=default_exploration_params,
        description='Шлях до параметрів Exploration Manager.',
    )

    # Повертаємо launch-опис: SLAM, Nav2 та Exploration Manager запускаються окремими процесами.
    return LaunchDescription([
        declare_use_sim_time,
        declare_autostart,
        declare_slam_params,
        declare_nav2_params,
        declare_exploration_params,
        slam,
        navigation,
        exploration_manager,
    ])
