import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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


def _create_locomotion_node(context):
    pkg_hexapod_controller = get_package_share_directory('hexapod_controller')
    locomotion_config_file = os.path.join(
        pkg_hexapod_controller, 'config', 'locomotion_controller.yaml'
    )

    overrides = {'use_sim_time': False}
    auto_stand_val = LaunchConfiguration('auto_stand').perform(context).strip()
    if auto_stand_val:
        lowered = auto_stand_val.lower()
        if lowered in ('true', '1'):
            overrides['auto_stand'] = True
        elif lowered in ('false', '0'):
            overrides['auto_stand'] = False
        else:
            raise ValueError(
                f"Invalid 'auto_stand' launch argument '{auto_stand_val}'; expected true/false/1/0."
            )

    gait_type_val = LaunchConfiguration('gait_type').perform(context).strip()
    if gait_type_val:
        overrides['gait_type'] = gait_type_val

    return [
        Node(
            package='hexapod_controller',
            executable='locomotion_engine_node',
            name='locomotion_engine_node',
            output='screen',
            parameters=[locomotion_config_file, overrides],
        )
    ]


def _create_imu_node(context):
    hw_params_path = LaunchConfiguration('hardware_params_file').perform(context)
    with open(hw_params_path, 'r', encoding='utf-8') as f:
        loaded = yaml.safe_load(f)
    hw_cfg = loaded if isinstance(loaded, dict) else {}

    raw_imu_cfg = hw_cfg.get('imu')
    imu_cfg = raw_imu_cfg if isinstance(raw_imu_cfg, dict) else {}
    raw_mount_rpy = imu_cfg.get('mount_rpy_deg')
    mount_rpy = raw_mount_rpy if isinstance(raw_mount_rpy, (list, tuple)) else [0.0, 0.0, 0.0]

    imu_params = {
        'use_sim_time': False,
        'i2c_device': str(imu_cfg.get('i2c_device', '/dev/i2c-1')),
        'i2c_address': int(str(imu_cfg.get('i2c_address', 0x28)), 0),
        'frame_id': str(imu_cfg.get('frame_id', 'base_link')),
        'publish_rate_hz': float(imu_cfg.get('publish_rate_hz', 100.0)),
        'mount_rpy_deg': [float(v) for v in mount_rpy],
    }

    return [
        Node(
            package='hexapod_hardware',
            executable='bno055_imu_node',
            name='bno055_imu_node',
            output='screen',
            parameters=[imu_params],
        )
    ]

def generate_launch_description():
    pkg_hexapod_bringup = get_package_share_directory('hexapod_bringup')
    pkg_hexapod_description = get_package_share_directory('hexapod_description')

    default_hardware_params = os.path.join(
        pkg_hexapod_bringup, 'config', 'hardware_params.yaml'
    )

    # Launch Arguments
    hardware_params_arg = DeclareLaunchArgument(
        name='hardware_params_file',
        default_value=default_hardware_params,
        description='Path to hardware_params.yaml for ST3215 servo mapping and offsets'
    )
    hardware_params_file = LaunchConfiguration('hardware_params_file')

    serial_port_arg = DeclareLaunchArgument(
        name='serial_port',
        default_value='',
        description='Serial device for Feetech ST3215 bus'
    )
    serial_port = LaunchConfiguration('serial_port')

    auto_stand_arg = DeclareLaunchArgument(
        name='auto_stand',
        default_value='',
        description='Optional override for auto_stand (empty = use locomotion_controller.yaml)'
    )

    gait_type_arg = DeclareLaunchArgument(
        name='gait_type',
        default_value='',
        description='Optional override for gait_type: tripod, quadruped, or wave (empty = use YAML)'
    )

    # Robot Description (Xacro with use_sim:=false)
    xacro_file = os.path.join(pkg_hexapod_description, 'urdf', 'hexapod.xacro')
    robot_description_content = Command([
        FindExecutable(name='xacro'),
        ' ', xacro_file,
        ' use_sim:=false',
        ' hardware_params_file:=', hardware_params_file,
        ' serial_port:=', serial_port,
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    controllers_file = os.path.join(
        pkg_hexapod_description, 'config', 'hexapod_controllers.yaml'
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': False}],
    )

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controllers_file, {'use_sim_time': False}],
        output='screen',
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

    bno055_imu_node = OpaqueFunction(function=_create_imu_node)
    locomotion_node = OpaqueFunction(function=_create_locomotion_node)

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

    return LaunchDescription([
        hardware_params_arg,
        serial_port_arg,
        auto_stand_arg,
        gait_type_arg,
        robot_state_publisher,
        ros2_control_node,
        bno055_imu_node,
        load_joint_state_broadcaster,
        load_fpc_after_jsb,
        start_locomotion_after_fpc,
    ])
