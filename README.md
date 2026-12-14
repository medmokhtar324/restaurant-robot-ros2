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

Cartographie (slam_toolbox) : voir `restaurant_robot_navigation/maps/LISEZMOI.md`. Cartes disponibles :
`maps/validation.yaml`. Points de service (tables) du monde validation :
`restaurant_robot_gazebo/config/points_validation.yaml`.

## Capteurs simulés

| Capteur | Repère(s) | Sujets ROS |
|---|---|---|
| LiDAR 2D RS-119 (±68°, vers l'avant) | `lidar_link` | `/scan` |
| Caméra de profondeur RS-135 n°1, horizontale | `camera_front_link`, `camera_front_optical_frame` | `/camera_front/depth/image_raw`, `/camera_front/depth/camera_info`, `/camera_front/points` |
| Caméra de profondeur RS-135 n°2, inclinée de 35° vers le sol | `camera_down_link`, `camera_down_optical_frame` | `/camera_down/depth/image_raw`, `/camera_down/depth/camera_info`, `/camera_down/points` |

Les deux caméras sont dans l'enveloppe avant commune de la CAO (`camera_depth_link`, z = 0,21 m) :
capteurs Gazebo `rgbd_camera` 160×120, 10 Hz, portée 0,2–6 m (paramètres provisoires dans
`restaurant_robot_description/xacro/params_capteurs_provisoires.xacro`).

Seuls l'image de profondeur et `camera_info` (repère optique) sont reliés depuis Gazebo. Le nuage
`/<caméra>/points` est calculé côté ROS par `depth_image_proc` (`point_cloud_xyz`, lancé par
`restaurant_robot_gazebo/launch/monde.launch.py`), comme il le serait sur le robot réel.
Dépendance : `sudo apt install ros-jazzy-depth-image-proc`.

Choix de la chaîne (banc d'essai sur la VM 4 vCPU sans GPU, monde validation) :

| Variante | Nuages reçus (Best Effort) | RTF |
|---|---|---|
| Nuage Gazebo 320×240 (+ correction du repère) | 1,8 / 2,7 Hz | 0,96 |
| depth_image_proc 320×240 | 1,5 / 1,7 Hz (10 Hz en Reliable) | 1,00 |
| Nuage Gazebo 160×120 (+ correction du repère) | 10 / 10 Hz | 1,00 |
| **depth_image_proc 160×120 (retenu)** | **10 / 10 Hz** | **1,00** |
| depthimage_to_laserscan 160×120 (caméra avant seule) | 10 Hz (LaserScan) | 1,00 |

En 320×240, les nuages (1,2 à 2,4 Mo) sont fragmentés et perdus par les abonnés Best Effort (costmaps Nav2).
En 160×120, toutes les variantes atteignent 10 Hz avec une charge CPU comparable (dominée par le rendu
des caméras). depth_image_proc est retenu pour trois raisons : même chaîne que sur le robot réel, repère
correct sans correction, messages plus petits (xyz seul).

## Navigation (Nav2)

```bash
ros2 launch restaurant_robot_bringup simulation.launch.py nav:=true slam:=false   # carte maps/<world>.yaml + AMCL
```

Dans RViz, bouton **Nav2 Goal** (ou action `navigate_to_pose`). Paramètres :
`restaurant_robot_navigation/config/nav2_params.yaml`.

| Costmap | Couche obstacles | Sources |
|---|---|---|
| locale (odom, 4×4 m, 5 Hz) | `VoxelLayer` 3D, 16 × 8 cm (0 à 1,28 m) | `/scan`, `/camera_front/points`, `/camera_down/points` |
| globale (map, 1 Hz) | `StaticLayer` (carte) + `ObstacleLayer` 2D | mêmes sources |

Les points des caméras entre 0,05 m (sol exclu) et 1,3 m (hauteur du robot) sont des obstacles,
jusqu'à 3 m (caméra avant) / 2 m (caméra inclinée). Vérifié dans le monde validation avec deux obstacles
invisibles pour le LiDAR (plateau suspendu à 0,70–0,75 m, boîte basse de 8 cm) : les deux sont létaux dans
les deux costmaps et le robot les contourne. Buts atteints à 7–11 cm / ≤ 5° de la pose réelle ;
RTF 0,99, CPU ~75 % (4 vCPU) avec Nav2 et les deux caméras à 10 Hz (sans RViz).

## Modèle physique des roues

Les roues motrices ont pour **collision une sphère R75** ; le visuel reste le maillage CAO de la roue
D150×40 (`restaurant_robot_description/xacro/roues.xacro`). Avec la physique DART, une collision
cylindrique touche le sol par les arêtes extérieures de la bande de roulement : la voie effective devient
~0,46 m au lieu de 0,42 m et l'odométrie surestime les rotations d'environ 9 %, ce qui fait échouer le
SLAM (carte tournée, murs en double). Erreur de cap mesurée sur un tour sur place : **31,6° avec le
cylindre, 0,26° avec la sphère** (ligne droite exacte dans les deux cas). L'essai 5 de
`essais_validation.py` vérifie désormais l'écart odométrie / réel en rotation (< 2 %).

Sur le robot réel, un écart de voie analogue (pneus larges, déformation) se corrige par
`wheel_separation_multiplier` dans `diff_drive_controllers.yaml`, après étalonnage.

## Limites connues

- **Plateaux de table (obstacles en hauteur) : couverture partielle.** Le LiDAR (z = 0,165 m) ne voit que
  les pieds de table. La caméra avant (z = 0,21 m, champ vertical ±33°) voit un plateau à 0,75 m de haut
  seulement à partir d'environ 0,85 m de distance : le `VoxelLayer` le marque alors (vérifié), mais il
  sort du champ quand le robot s'en approche (il reste mémorisé dans la costmap tant qu'aucun rayon ne
  l'efface). Au-dessus de ~1 m (tête du robot à 1,29 m), rien n'est vu de près. À compléter plus tard :
  caméra haute inclinée vers le bas (par exemple à l'emplacement de la caméra RGB RS-216, z = 1,055 m).
- **LiDAR aveugle vers l'arrière et sur les côtés** (champ ±68°, imposé par la coque) : marche arrière
  désactivée dans Nav2.
- **Machine sans GPU** (rendu logiciel) : caméras limitées à 160×120 à 10 Hz (voir le banc d'essai ci-dessus).
  La simulation tourne à environ 1,0× le temps réel sans RViz, et un peu moins avec RViz ou la fenêtre Gazebo.
