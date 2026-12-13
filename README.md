# Robot serveur autonome REV-B : simulation (ROS 2 Jazzy + Gazebo Harmonic)

Stage NEXOR Robotics / ENISO : étude, conception et simulation d'un robot serveur autonome pour la
restauration intelligente.

## Paquets

| Paquet | Rôle |
|---|---|
| `restaurant_robot_description` | URDF/xacro du robot (CAO REV-B), capteurs simulés |
| `restaurant_robot_gazebo` | Mondes (`validation`, `restaurant`), apparition du robot, pont ros_gz |
| `restaurant_robot_control` | ros2_control, diff_drive_controller, relais `/cmd_vel` |
| `restaurant_robot_bringup` | `simulation.launch.py` : lance toute la simulation |
| `restaurant_robot_navigation` | slam_toolbox, Nav2, cartes |
| `restaurant_robot_application` | Essais de validation, missions de livraison |

## Lancement

```bash
ros2 launch restaurant_robot_bringup simulation.launch.py              # Gazebo + RViz
ros2 launch restaurant_robot_bringup simulation.launch.py gui:=false   # Gazebo sans fenêtre (plus léger)
ros2 run teleop_twist_keyboard teleop_twist_keyboard                   # téléopération (Twist sur /cmd_vel)
```

## Capteurs simulés

| Capteur | Repère(s) | Sujets ROS |
|---|---|---|
| LiDAR 2D RS-119 (±68°, vers l'avant) | `lidar_link` | `/scan` |
| Caméra de profondeur RS-135 n°1, horizontale | `camera_front_link`, `camera_front_optical_frame` | `/camera_front/depth/image_raw`, `/camera_front/camera_info`, `/camera_front/points` |
| Caméra de profondeur RS-135 n°2, inclinée de 35° vers le sol | `camera_down_link`, `camera_down_optical_frame` | `/camera_down/depth/image_raw`, `/camera_down/camera_info`, `/camera_down/points` |

Les deux caméras sont dans l'enveloppe avant commune de la CAO (`camera_depth_link`, z = 0,21 m) :
capteurs Gazebo `rgbd_camera` 320×240, 10 Hz, portée 0,2–6 m (paramètres provisoires dans
`restaurant_robot_description/xacro/params_capteurs_provisoires.xacro`).

L'image de profondeur et `camera_info` sont dans le repère optique. Le nuage de points de Gazebo est
calculé en convention robot (X devant) : le nœud `nuage_repere_relais` (paquet `restaurant_robot_gazebo`)
corrige son `frame_id` en `<caméra>_link`.

## Limites connues

- **Plateaux de table (obstacles en hauteur) non détectés.** Le LiDAR (z = 0,165 m) et les deux caméras
  (z = 0,21 m, l'une horizontale, l'autre inclinée vers le sol) voient les pieds de table, pas le plateau.
  Un plateau en porte-à-faux au-dessus de la hauteur des capteurs peut donc heurter les plateaux ou la tête
  du robot (hauteur 1,29 m). À traiter plus tard : caméra haute inclinée vers le bas (par exemple à
  l'emplacement de la caméra RGB RS-216, z = 1,055 m) et/ou `VoxelLayer` Nav2 avec une hauteur max
  d'obstacle égale à la hauteur du robot.
- **LiDAR aveugle vers l'arrière et sur les côtés** (champ ±68°, imposé par la coque) : marche arrière
  désactivée dans Nav2.
- **Machine sans GPU** (rendu logiciel) : la simulation tourne à environ 0,8× le temps réel. Les nuages de
  points des caméras arrivent à environ 2 Hz seulement (au lieu de 10 Hz), alors que les images de
  profondeur arrivent à environ 8 Hz.
