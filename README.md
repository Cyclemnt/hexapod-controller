# Hexapod ROS 2 Controller

This repository contains the ROS 2 packages (C++20) used to simulate and control an 18-DOF hexapod robot (6 legs, 3 axes per leg: coxa, femur, tibia). The hardware target relies on Feetech STS3215 serial bus servos and a Bosch BNO055 IMU over I2C.

## Repository layout

* `hexapod_core`: pure C++ library (inverse/forward kinematics, gait scheduling, quintic swing trajectories, proprioceptive contact detection, and terrain adaptation). No ROS dependencies.
* `hexapod_controller`: ROS 2 node (`locomotion_engine_node`) wrapping `hexapod_core`, handling velocity and posture commands, and publishing kinematic odometry.
* `hexapod_hardware`: `ros2_control` plugin for the STS3215 half-duplex UART bus (with voltage/temperature monitoring and emergency stop) and an I2C driver for the BNO055.
* `hexapod_description`: URDF/Xacro models, STL meshes, Gazebo Sim worlds, and RViz configuration.
* `hexapod_bringup`: launch files (simulation and hardware), servo calibration (`hardware_params.yaml`), and keyboard teleoperation script.

## Build

From the root of your ROS 2 workspace:

```bash
colcon build --packages-select hexapod_core hexapod_controller hexapod_hardware hexapod_description hexapod_bringup
source install/setup.bash
```

## Usage

### Simulation (Gazebo Sim)

```bash
ros2 launch hexapod_bringup hexapod_sim.launch.py
```

Common arguments:

* `headless:=true` to run Gazebo without a GUI.
* `world:=/path/to/world.sdf` to load a different world (defaults to `hexapod_terrain.sdf`).
* `spawn_z:=0.18` to adjust the initial spawn height.

### Real hardware

Check the serial port and joint offsets in `hexapod_bringup/config/hardware_params.yaml`, then launch:

```bash
ros2 launch hexapod_bringup hardware.launch.py serial_port:=/dev/ttyAMA0
```

Optional overrides for `locomotion_controller.yaml`:

* `gait_type:=tripod` (values: `tripod`, `quadruped`, `wave`).
* `auto_stand:=true` (stands the robot up on startup).

### Keyboard teleoperation

In a second terminal:

```bash
ros2 run hexapod_bringup teleop_keyboard
```

Main bindings (ZQSD or arrow keys):

* `z`/`s`: forward / backward.
* `a`/`e`: strafe left / right.
* `q`/`d`: turn left / right.
* `+`/`-`: adjust speed in 10% steps.
* `1` / `2`: stand / sit.
* `Space` or `x`: stop walking.
* `k` then `y`: hardware E-stop (disables torque on all 18 servos).
* `r` then `y`: safety reset and gradual torque re-enable.

## ROS 2 interfaces

### Topics

| Topic | Type | Direction | Purpose |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Sub | Velocity command (`linear.x`, `linear.y`, `angular.z`) |
| `/hexapod/body_pose_cmd` | `geometry_msgs/msg/Pose` | Sub | Chassis position and orientation relative to the feet |
| `/joint_states` | `sensor_msgs/msg/JointState` | Sub | Feedback from all 18 joints (position, velocity, effort) |
| `/imu/data` | `sensor_msgs/msg/Imu` | Sub | Orientation from the BNO055 (or simulated IMU) |
| `/forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | Pub | Joint position commands sent to `ros2_control` |
| `/odom` | `nav_msgs/msg/Odometry` | Pub | Kinematic odometry computed from stance legs |
| `/hexapod/hardware_status` | `diagnostic_msgs/msg/DiagnosticArray` | Pub | Min/average voltage, max temperature, and servo error mask |

### Services

* `/hexapod/stand` (`std_srvs/srv/Trigger`): transitions to the standing posture. Rejected while walking.
* `/hexapod/sit` (`std_srvs/srv/Trigger`): transitions to the sitting posture. Rejected while walking.
* `/hexapod/estop` (`std_srvs/srv/Trigger`): broadcasts torque disable to all servos (handled on a dedicated thread).
* `/hexapod/reset_safety` (`std_srvs/srv/Trigger`): reads current positions, re-enables torque, and ramps back to the commanded pose over 2.5 s.

## Configuration

* `hexapod_controller/config/locomotion_controller.yaml`: control loop rate (50 Hz default), posture geometry, gait type, `duty_factor`, contact detection thresholds (`enable_contact_detection`), slope compensation (`enable_terrain_adaptation`), and `odom -> base_footprint` TF broadcasting.
* `hexapod_bringup/config/hardware_params.yaml`: serial port, baud rate (1,000,000 bps), LiPo (`min_voltage_v`) and thermal (`max_temperature_c`) protection thresholds, IMU mounting orientation (`mount_rpy_deg`), and the 18-servo table (ID, `zero_offset`, `direction`).