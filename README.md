# Hexapod Workspace (`hexapod_ws`)

18-DOF omnidirectional hexapod robot running on **ROS 2 Jazzy**, **Gazebo Harmonic**, and **Raspberry Pi 5** (18x Feetech ST3215 servos + Bosch BNO055 IMU).

---

## Workspace Architecture

| Package | Role |
| :--- | :--- |
| **`hexapod_core`** | Pure C++20 locomotion library (zero ROS dependencies): analytical leg kinematics, `GaitScheduler` (tripod/quadruped/wave), `SwingTrajectoryGenerator` ($C^2$ quintic splines), `ContactDetector` (touchdown/probing/obstacle & side-jam reflex), `TerrainEstimator` (least-squares plane fit + IMU fusion), and `LocomotionEngine`. |
| **`hexapod_description`** | URDF/Xacro model (`use_sim:=true/false`), 5 shared STL meshes, Gazebo Sim plugins + BNO055 virtual IMU, `ros2_control` config, and `hexapod_terrain.sdf` test world. |
| **`hexapod_controller`** | ROS 2 integration (`locomotion_engine_node`) subscribing to `/cmd_vel`, `/joint_states`, `/imu/data`, `/hexapod/body_pose_cmd`, `/hexapod/body_twist_cmd`, and exposing `/hexapod/stand` & `/hexapod/sit` services. |
| **`hexapod_hardware`** | Low-level Linux drivers & `ros2_control` plugin: `PosixSerialPort` + `Sts3215Bus` (1 Mbps, `SyncWrite`/`SyncRead`, round-robin voltage/temp/error telemetry & safety torque cutoff), `HexapodSystemHardware`, and `PosixI2cBus` + `Bno055Driver` + `bno055_imu_node`. |
| **`hexapod_bringup`** | Simulation (`hexapod_sim.launch.py`), real hardware (`hardware.launch.py`), hardware config (`hardware_params.yaml`), and omnidirectional keyboard teleop (`teleop_keyboard`). |

---

## Build & Test

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --event-handlers console_direct+
```

---

## Simulation (Gazebo Harmonic)

1. Launch simulation + `locomotion_engine_node`:
```bash
source install/setup.bash
ros2 launch hexapod_bringup hexapod_sim.launch.py
```
*(Headless mode: add `headless:=true`)*

2. Launch keyboard teleop in a second terminal:
```bash
source install/setup.bash
ros2 run hexapod_bringup teleop_keyboard
```
- **Move**: `z`/`s` (forward/back), `a`/`e` (strafe left/right), `q`/`d` (turn), `+`/`-` (speed), `Space` (stop)
- **Posture**: `1` (`/hexapod/stand`), `2` (`/hexapod/sit`)

---

## Real Hardware (Raspberry Pi 5)

Launch `ros2_control_node` (`HexapodSystemHardware` on `/dev/ttyAMA0` @ 1 Mbps), `bno055_imu_node` (`/dev/i2c-1`), and `locomotion_engine_node`:
```bash
source install/setup.bash
ros2 launch hexapod_bringup hardware.launch.py
```

Safety & diagnostics:
- LiPo under-voltage (`min_voltage_v: 6.5` for 2S, `9.6` for 3S), over-temperature (`max_temperature_c: 70`), and hardware error flags are monitored in round-robin and cut torque automatically after `fault_debounce_count` (`3`) consecutive faults.
- Aggregated health diagnostics are published at `2 Hz` on `/hexapod/hardware_status` (`diagnostic_msgs/msg/DiagnosticArray`).
