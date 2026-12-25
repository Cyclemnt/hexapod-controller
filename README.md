# hexapod_ws

Contrôleur ROS 2 / C++20 pour un hexapode 18 DDL (6 pattes, 3 axes par patte) équipé de 18 servos Feetech ST3215 et d'une IMU Bosch BNO055. Cible : ROS 2 Jazzy, Gazebo Harmonic, Raspberry Pi 5.

## Packages

- `hexapod_core` : bibliothèque C++20 sans dépendance ROS (cinématique analytique, ordonnanceur de marche `tripod`/`quadruped`/`wave`, trajectoires de swing quintiques C², détection proprioceptive de contact/obstacle, estimation de plan terrain, `LocomotionEngine`). Limites logicielles : coxa `±1.00 rad`, fémur/tibia `±1.40 rad` (strictement à l'intérieur des limites matérielles).
- `hexapod_description` : modèle URDF/Xacro (`use_sim:=true/false`), maillages STL, config `ros2_control`, plugins Gazebo et monde de test `hexapod_terrain.sdf`.
- `hexapod_controller` : nœud `locomotion_engine_node` (`/cmd_vel`, `/joint_states`, `/imu/data`, `/hexapod/body_pose_cmd`, `/odom`, services `/hexapod/stand` et `/hexapod/sit`). La détection de contact et l'adaptation au terrain sont pilotées par les booléens `enable_contact_detection` et `enable_terrain_adaptation` dans `config/locomotion_controller.yaml` (tous deux à `false` par défaut).
- `hexapod_hardware` : drivers Linux (`PosixSerialPort` + `Sts3215Bus` à 1 Mbps, `PosixI2cBus` + `Bno055Driver` + `bno055_imu_node`) et plugin `ros2_control` `HexapodSystemHardware`.
- `hexapod_bringup` : launch files simulation et robot réel, calibration matériel (`config/hardware_params.yaml`) et téléopération clavier (`teleop_keyboard`).

## Compilation

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Simulation (Gazebo Harmonic)

```bash
source install/setup.bash
ros2 launch hexapod_bringup hexapod_sim.launch.py
# Mode headless : headless:=true
```

Dans un second terminal :

```bash
source install/setup.bash
ros2 run hexapod_bringup teleop_keyboard
```

Commandes : `z`/`s` (avant/arrière), `a`/`e` (latéral), `q`/`d` (rotation), `+`/`-` (vitesse), `Espace` (stop), `1` (`/hexapod/stand`), `2` (`/hexapod/sit`).

## Robot réel (Raspberry Pi 5)

```bash
source install/setup.bash
ros2 launch hexapod_bringup hardware.launch.py
```

### Sécurité et diagnostics

Paramètres dans `src/hexapod_bringup/config/hardware_params.yaml` :

- Coupure du couple (`shutdown_on_fault: true`) après `fault_debounce_count` (`3`) défauts consécutifs : sous-tension (`min_voltage_v: 10.80`), surchauffe (`max_temperature_c: 55`) ou erreur matérielle servo.
- Watchdog commande côté hardware : maintient la position mesurée si plus aucune commande n'arrive sur `/forward_position_controller/commands` pendant `command_watchdog_timeout_sec` (`1.0 s`) après la première réception.
- Diagnostic publié à 2 Hz sur `/hexapod/hardware_status` (`diagnostic_msgs/msg/DiagnosticArray`).
- Services de sécurité :
  - `/hexapod/estop` : coupe immédiatement le couple sur les 18 servos.
  - `/hexapod/reset_safety` : efface les défauts, recale la commande sur la position mesurée et réactive le couple.

L'orientation physique de la BNO055 est configurée uniquement via le paramètre `mount_rpy_deg` dans `src/hexapod_bringup/launch/hardware.launch.py` (actuellement `[0.0, 180.0, 0.0]`).
