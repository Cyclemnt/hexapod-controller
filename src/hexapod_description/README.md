# hexapod_description

URDF/Xacro description and Gazebo Harmonic / `ros2_control` configuration for the 18-DOF hexapod (6 legs × 3 axes: coxa, femur, tibia, driven by Feetech STS3215-C018 servos).

## Leg conventions

| Index | Position | Coxa (yaw) | Femur (pitch) | Tibia (pitch) |
| :--- | :--- | :--- | :--- | :--- |
| 0 | Front-left | `leg_0_coxa_joint` | `leg_0_femur_joint` | `leg_0_tibia_joint` |
| 1 | Middle-left | `leg_1_coxa_joint` | `leg_1_femur_joint` | `leg_1_tibia_joint` |
| 2 | Rear-left | `leg_2_coxa_joint` | `leg_2_femur_joint` | `leg_2_tibia_joint` |
| 3 | Rear-right | `leg_3_coxa_joint` | `leg_3_femur_joint` | `leg_3_tibia_joint` |
| 4 | Middle-right | `leg_4_coxa_joint` | `leg_4_femur_joint` | `leg_4_tibia_joint` |
| 5 | Front-right | `leg_5_coxa_joint` | `leg_5_femur_joint` | `leg_5_tibia_joint` |

URDF/hardware joint limits: coxa `±1.10 rad`, femur `±1.57 rad`, tibia `±1.57 rad`.

## Link hierarchy (per leg `i`)

- `base_footprint`
  - `base_link` (chassis + visuals/collisions of the 6 coxa servos)
    - `leg_i_coxa`
      - `leg_i_femur` (includes visuals/collisions of femur and tibia servos)
        - `leg_i_tibia` (includes the foot contact sphere)
          - `leg_i_foot` (fixed frame at the foot center)

## Contents

- `config/`: RViz configs (`display.rviz`, `gazebo.rviz`), controller config (`hexapod_controllers.yaml`), and Gazebo bridge config (`ros_gz_bridge_gazebo.yaml`).
- `launch/`: `display.launch.py` (RViz + joint sliders) and `gazebo.launch.py` (Gazebo + bridge + controllers).
- `meshes/`: 5 shared STL files (`base_link`, `coxa`, `femur`, `tibia`, `st3215`).
- `urdf/`: `hexapod.xacro`, `hexapod.gazebo`, `hexapod.ros2_control.xacro` (loads `hardware_params.yaml` when `use_sim:=false`, including hardware watchdog parameters), `materials.xacro`.
- `worlds/`: `hexapod_terrain.sdf` (flat ground, 12° ramp, step, ditch).

## Usage

```bash
colcon build --packages-select hexapod_description
source install/setup.bash

# RViz visualization with joint sliders
ros2 launch hexapod_description display.launch.py

# Gazebo simulation only
ros2 launch hexapod_description gazebo.launch.py
```

Check loaded controllers:

```bash
ros2 control list_controllers
```
