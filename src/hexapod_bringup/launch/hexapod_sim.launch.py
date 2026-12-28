"""Launch file for Gazebo Sim simulation of the hexapod robot."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate the launch description for Gazebo Sim and ros2_control."""
    pkg_hexapod_description = get_package_share_directory('hexapod_description')
    pkg_hexapod_controller = get_package_share_directory('hexapod_controller')


    # Launch Arguments
    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    world_arg = DeclareLaunchArgument(
        name='world',
        default_value=os.path.join(pkg_hexapod_description, 'worlds', 'hexapod_terrain.sdf'),
        description='Path to the Gazebo SDF world file'
    )
    world = LaunchConfiguration('world')

    headless_arg = DeclareLaunchArgument(
        name='headless',
        default_value='false',
        description='Run Gazebo headless (no GUI) if true'
    )
    headless = LaunchConfiguration('headless')

    load_controllers_arg = DeclareLaunchArgument(
        name='load_controllers',
        default_value='true',
        description='Whether to automatically spawn ros2_control controllers'
    )
    load_controllers = LaunchConfiguration('load_controllers')

    locomotion_config_arg = DeclareLaunchArgument(
        name='locomotion_config',
        default_value=os.path.join(pkg_hexapod_controller, 'config', 'locomotion_controller.yaml'),
        description='Path to locomotion controller parameters YAML'
    )
    locomotion_config = LaunchConfiguration('locomotion_config')

    spawn_z_arg = DeclareLaunchArgument(
        name='spawn_z',
        default_value='0.18',
        description='Initial spawn height (Z) in meters'
    )
    spawn_z = LaunchConfiguration('spawn_z')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_hexapod_description, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'world': world,
            'headless': headless,
            'spawn_z': spawn_z,
            'load_controllers': load_controllers,
        }.items()
    )

    # Locomotion Engine Node
    locomotion_node = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='hexapod_controller',
                executable='locomotion_engine_node',
                name='locomotion_engine_node',
                output='screen',
                parameters=[
                    locomotion_config,
                    {'use_sim_time': use_sim_time}
                ]
            )
        ]
    )

    return LaunchDescription([
        use_sim_time_arg,
        world_arg,
        headless_arg,
        spawn_z_arg,
        load_controllers_arg,
        locomotion_config_arg,
        gazebo_launch,
        locomotion_node,
    ])
