import os
import shlex
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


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


def _create_gazebo_launch(context):
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    world_val = LaunchConfiguration('world').perform(context)
    headless_val = LaunchConfiguration('headless').perform(context).strip().lower()
    if headless_val in ('true', '1'):
        flags = '-s -r -v 3'
    elif headless_val in ('false', '0'):
        flags = '-r -v 3'
    else:
        raise ValueError(
            f"Invalid 'headless' launch argument '{headless_val}'; expected true/false/1/0."
        )
    gz_args = f'{flags} {shlex.quote(world_val)}'
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': gz_args}.items(),
        )
    ]


def generate_launch_description():
    pkg_hexapod_description = get_package_share_directory('hexapod_description')

    # Parent directory of 'hexapod_description' in install/share
    # Required for Gazebo Sim to resolve 'model://hexapod_description/meshes/...'
    install_share_dir = os.path.dirname(pkg_hexapod_description)

    gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=install_share_dir
    )

    controllers_arg = DeclareLaunchArgument(
        name='load_controllers',
        default_value='true',
        description='Whether to automatically spawn ros2_control controllers'
    )
    load_controllers = LaunchConfiguration('load_controllers')

    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    world_arg = DeclareLaunchArgument(
        name='world',
        default_value='empty.sdf',
        description='Path to the Gazebo SDF world file'
    )
    world = LaunchConfiguration('world')

    headless_arg = DeclareLaunchArgument(
        name='headless',
        default_value='false',
        description='Run Gazebo headless (no GUI) if true'
    )
    headless = LaunchConfiguration('headless')

    spawn_z_arg = DeclareLaunchArgument(
        name='spawn_z',
        default_value='0.18',
        description='Initial spawn height (Z) in meters'
    )
    spawn_z = LaunchConfiguration('spawn_z')

    robot_description_file = os.path.join(pkg_hexapod_description, 'urdf', 'hexapod.xacro')
    ros_gz_bridge_config = os.path.join(pkg_hexapod_description, 'config', 'ros_gz_bridge_gazebo.yaml')

    controllers_file = os.path.join(
        pkg_hexapod_description, 'config', 'hexapod_controllers.yaml'
    )

    robot_description_config = xacro.process_file(robot_description_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': use_sim_time}],
    )

    gazebo = OpaqueFunction(function=_create_gazebo_launch)

    spawn_robot_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'hexapod',
            '-allow_renaming', 'false',
            '-x', '0.0',
            '-y', '0.0',
            '-z', spawn_z,
            '-Y', '0.0'
        ],
        output='screen'
    )

    spawn_robot = TimerAction(
        period=3.0,
        actions=[spawn_robot_node]
    )

    # Automatically load ros2_control controllers after the robot is spawned
    load_joint_state_broadcaster = Node(
        condition=IfCondition(load_controllers),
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
        condition=IfCondition(load_controllers),
        package='controller_manager',
        executable='spawner',
        arguments=[
            'forward_position_controller',
            '--param-file', controllers_file,
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )

    load_jsb_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot_node,
            on_exit=_on_exit_if_ok(
                [load_joint_state_broadcaster], 'ros_gz_sim create'
            ),
        )
    )

    load_fpc_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=load_joint_state_broadcaster,
            on_exit=_on_exit_if_ok(
                [load_forward_position_controller], 'joint_state_broadcaster spawner'
            ),
        )
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': ros_gz_bridge_config}, {'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([
        gz_resource_path,
        controllers_arg,
        use_sim_time_arg,
        world_arg,
        headless_arg,
        spawn_z_arg,
        gazebo,
        spawn_robot,
        ros_gz_bridge,
        robot_state_publisher,
        load_jsb_after_spawn,
        load_fpc_after_jsb,
    ])
