# hexapod_description

Description URDF/Xacro et configuration Gazebo Harmonic / `ros2_control` de l'hexapode 18 DDL (6 pattes × 3 axes : coxa, fémur, tibia, actionnés par des servos Feetech STS3215-C018).

## Convention des pattes

| Indice | Position | Coxa (yaw) | Fémur (pitch) | Tibia (pitch) |
| :--- | :--- | :--- | :--- | :--- |
| 0 | Avant-gauche | `leg_0_coxa_joint` | `leg_0_femur_joint` | `leg_0_tibia_joint` |
| 1 | Milieu-gauche | `leg_1_coxa_joint` | `leg_1_femur_joint` | `leg_1_tibia_joint` |
| 2 | Arrière-gauche | `leg_2_coxa_joint` | `leg_2_femur_joint` | `leg_2_tibia_joint` |
| 3 | Arrière-droite | `leg_3_coxa_joint` | `leg_3_femur_joint` | `leg_3_tibia_joint` |
| 4 | Milieu-droite | `leg_4_coxa_joint` | `leg_4_femur_joint` | `leg_4_tibia_joint` |
| 5 | Avant-droite | `leg_5_coxa_joint` | `leg_5_femur_joint` | `leg_5_tibia_joint` |

Limites URDF/matériel : coxa `±1.10 rad`, fémur `±1.57 rad`, tibia `±1.57 rad`.

## Arborescence cinématique (par patte `i`)

- `base_footprint`
  - `base_link` (châssis + visuels/collisions des 6 servos de coxa)
    - `leg_i_coxa`
      - `leg_i_femur` (inclut les visuels/collisions des servos fémur et tibia)
        - `leg_i_tibia` (inclut la sphère de contact au pied)
          - `leg_i_foot` (repère fixe au centre du pied)

## Contenu

- `config/` : configs RViz (`display.rviz`, `gazebo.rviz`), contrôleurs (`hexapod_controllers.yaml`) et bridge Gazebo (`ros_gz_bridge_gazebo.yaml`).
- `launch/` : `display.launch.py` (RViz + sliders) et `gazebo.launch.py` (Gazebo + bridge + contrôleurs).
- `meshes/` : 5 STL partagés (`base_link`, `coxa`, `femur`, `tibia`, `st3215`).
- `urdf/` : `hexapod.xacro`, `hexapod.gazebo`, `hexapod.ros2_control.xacro` (charge `hardware_params.yaml` quand `use_sim:=false`, y compris les paramètres du watchdog matériel), `materials.xacro`.
- `worlds/` : `hexapod_terrain.sdf` (plat, pente 12°, marche, fossé).

## Utilisation

```bash
colcon build --packages-select hexapod_description
source install/setup.bash

# Visualisation RViz avec sliders
ros2 launch hexapod_description display.launch.py

# Simulation Gazebo seule
ros2 launch hexapod_description gazebo.launch.py
```

Vérifier les contrôleurs chargés :

```bash
ros2 control list_controllers
```
