# hexapod_ws

ROS 2 / C++20 controller for an 18-DOF hexapod (6 legs, 3 axes per leg) using 18 Feetech ST3215 servos and a Bosch BNO055 IMU. Targets ROS 2 Jazzy, Gazebo Harmonic, and Raspberry Pi 5.

## Packages

- `hexapod_core`: C++20 library with no ROS dependency (analytical leg kinematics, `tripod`/`quadruped`/`wave` gait scheduler, C² quintic swing trajectories, proprioceptive contact/obstacle detection, terrain plane estimator, `LocomotionEngine`). Software limits: coxa `±1.00 rad`, femur/tibia `±1.40 rad` (strictly inside hardware limits).
- `hexapod_description`: URDF/Xacro model (`use_sim:=true/false`), STL meshes, `ros2_control` config, Gazebo plugins, and the `hexapod_terrain.sdf` test world.
- `hexapod_controller`: `locomotion_engine_node` (`/cmd_vel`, `/joint_states`, `/imu/data`, `/hexapod/body_pose_cmd`, `/odom`, services `/hexapod/stand` and `/hexapod/sit`). Contact detection and terrain adaptation are gated by `enable_contact_detection` and `enable_terrain_adaptation` in `config/locomotion_controller.yaml` (both `false` by default).
- `hexapod_hardware`: Linux drivers (`PosixSerialPort` + `Sts3215Bus` at 1 Mbps, `PosixI2cBus` + `Bno055Driver` + `bno055_imu_node`) and the `HexapodSystemHardware` `ros2_control` plugin.
- `hexapod_bringup`: simulation and hardware launch files, hardware calibration (`config/hardware_params.yaml`), and keyboard teleop (`teleop_keyboard`).

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Simulation (Gazebo Harmonic)

```bash
source install/setup.bash
ros2 launch hexapod_bringup hexapod_sim.launch.py
# Headless mode: headless:=true
```

In a second terminal:

```bash
source install/setup.bash
ros2 run hexapod_bringup teleop_keyboard
```

Keys: `z`/`s` (forward/back), `a`/`e` (strafe), `q`/`d` (turn), `+`/`-` (speed), `Space` (stop), `1` (`/hexapod/stand`), `2` (`/hexapod/sit`).

## Real Hardware (Raspberry Pi 5)

```bash
source install/setup.bash
ros2 launch hexapod_bringup hardware.launch.py
```

### Safety and diagnostics

Configured in `src/hexapod_bringup/config/hardware_params.yaml`:

- Torque cutoff (`shutdown_on_fault: true`) after `fault_debounce_count` (`3`) consecutive faults: under-voltage (`min_voltage_v: 10.80`), over-temperature (`max_temperature_c: 55`), or servo hardware error flags.
- Hardware command watchdog: holds the measured position if no command arrives on `/forward_position_controller/commands` for `command_watchdog_timeout_sec` (`1.0 s`) after the first received message.
- Diagnostics published at 2 Hz on `/hexapod/hardware_status` (`diagnostic_msgs/msg/DiagnosticArray`).
- Safety services:
  - `/hexapod/estop`: immediately disables torque on all 18 servos.
  - `/hexapod/reset_safety`: clears latched faults, resets commands to measured positions, and re-enables torque.

Physical BNO055 mounting orientation is set exclusively through `mount_rpy_deg` in `src/hexapod_bringup/launch/hardware.launch.py` (currently `[0.0, 180.0, 0.0]`).
