"""Launch file for Gazebo Sim simulation of the hexapod robot."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _on_exit_if_ok(actions, label):
    def _handler(event, _context):
        if event.returncode == 0:
            return actions
        return [
            LogInfo(
                msg=f'[ERROR] {label} exited with return code {event.returncode}; skipping dependent actions.'
            )
        ]

    return _handler


def _launch_setup(context):
    pkg_hexapod_description = get_package_share_directory('hexapod_description')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    spawn_z = LaunchConfiguration('spawn_z')
    locomotion_config = LaunchConfiguration('locomotion_config')

    load_controllers_val = LaunchConfiguration('load_controllers').perform(context).strip().lower()
    if load_controllers_val in ('true', '1'):
        should_load_controllers = True
    elif load_controllers_val in ('false', '0'):
        should_load_controllers = False
    else:
        raise ValueError(
            f"Invalid 'load_controllers' launch argument '{load_controllers_val}'; expected true/false/1/0."
        )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_hexapod_description, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'world': world,
            'headless': headless,
            'spawn_z': spawn_z,
            'load_controllers': 'false',
        }.items()
    )

    locomotion_node = Node(
        package='hexapod_controller',
        executable='locomotion_engine_node',
        name='locomotion_engine_node',
        output='screen',
        parameters=[
            locomotion_config,
            # The contact model is fitted on the real servos, not on Gazebo efforts.
            {'use_sim_time': use_sim_time, 'enable_contact_detection': False}
        ]
    )

    if not should_load_controllers:
        return [gazebo_launch, locomotion_node]

    controllers_file = os.path.join(
        pkg_hexapod_description, 'config', 'hexapod_controllers.yaml'
    )

    load_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--param-file', controllers_file,
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )

    load_forward_position_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'forward_position_controller',
            '--param-file', controllers_file,
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )

    load_fpc_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=load_joint_state_broadcaster,
            on_exit=_on_exit_if_ok(
                [load_forward_position_controller], 'joint_state_broadcaster spawner'
            ),
        )
    )

    start_locomotion_after_fpc = RegisterEventHandler(
        OnProcessExit(
            target_action=load_forward_position_controller,
            on_exit=_on_exit_if_ok(
                [locomotion_node], 'forward_position_controller spawner'
            ),
        )
    )

    return [
        gazebo_launch,
        load_joint_state_broadcaster,
        load_fpc_after_jsb,
        start_locomotion_after_fpc,
    ]


def generate_launch_description():
    """Generate the launch description for Gazebo Sim and ros2_control."""
    pkg_hexapod_description = get_package_share_directory('hexapod_description')
    pkg_hexapod_controller = get_package_share_directory('hexapod_controller')

    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    world_arg = DeclareLaunchArgument(
        name='world',
        default_value=os.path.join(pkg_hexapod_description, 'worlds', 'hexapod_terrain.sdf'),
        description='Path to the Gazebo SDF world file'
    )

    headless_arg = DeclareLaunchArgument(
        name='headless',
        default_value='false',
        description='Run Gazebo headless (no GUI) if true'
    )

    load_controllers_arg = DeclareLaunchArgument(
        name='load_controllers',
        default_value='true',
        description='Whether to automatically spawn ros2_control controllers'
    )

    locomotion_config_arg = DeclareLaunchArgument(
        name='locomotion_config',
        default_value=os.path.join(pkg_hexapod_controller, 'config', 'locomotion_controller.yaml'),
        description='Path to locomotion controller parameters YAML'
    )

    spawn_z_arg = DeclareLaunchArgument(
        name='spawn_z',
        default_value='0.18',
        description='Initial spawn height (Z) in meters'
    )

    return LaunchDescription([
        use_sim_time_arg,
        world_arg,
        headless_arg,
        spawn_z_arg,
        load_controllers_arg,
        locomotion_config_arg,
        OpaqueFunction(function=_launch_setup),
    ])
