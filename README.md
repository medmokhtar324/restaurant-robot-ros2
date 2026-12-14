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
| `restaurant_robot_application` | Essais de validation, mission de service (`mission.launch.py`) |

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

## Mission de service (tables)

```bash
ros2 launch restaurant_robot_application mission.launch.py                     # simulation + Nav2 + mission
ros2 launch restaurant_robot_application mission.launch.py ordre:="[table_3_cylindre, table_1_boite_nord_est]" pause:=5.0
ros2 launch restaurant_robot_application mission.launch.py gui:=false rviz:=false arret_fin:=true   # sans fenêtres
```

`mission_tables.py` lit `restaurant_robot_gazebo/config/points_<world>.yaml`, envoie un `NavigateToPose`
vers chaque table (ordre configurable), s'arrête `pause` s (3 s par défaut), puis revient à `station_depart`.
En cas d'échec : costmaps vidées, 1 nouvelle tentative (`tentatives:=2`), sinon table ignorée.
Bilan dans le terminal et en CSV (`~/ros2_ws/resultats/mission_<date>.csv`) : résultat, essais, durée,
distance parcourue, erreurs de position et d'orientation, critère T03. **Distance et erreurs sont mesurées
sur la vérité terrain Gazebo** (`/ground_truth/odom`), pas sur l'estimée AMCL.

Mission complète du monde validation (VM 4 vCPU sans GPU, sans fenêtres) :

| But | Résultat | Essais | Durée (s) | Distance (m) | Erreur (cm) | Erreur (°) | T03 (< 10 cm) |
|---|---|---|---|---|---|---|---|
| table_3_cylindre | succès | 1 | 10,5 | 2,37 | 4,2 | 4,6 | OK |
| table_1_boite_nord_est | succès | 1 | 12,1 | 2,92 | 6,9 | 3,2 | OK |
| table_4_coin_sud_est | succès | 1 | 12,7 | 3,89 | 9,2 | 7,9 | OK |
| table_2_boite_sud_ouest | succès | 1 | 18,2 | 4,88 | 6,0 | 6,0 | OK |
| station_depart (retour) | succès | 1 | 9,4 | 2,17 | 7,4 | 7,6 | OK |
| **Total** | **5/5** | | **77,4** (temps simulé) | **16,23** | | | |

Gestion d'échec vérifiée (table placée dans un obstacle) : refusée deux fois par Nav2, ignorée, la mission
continue puis revient à la base.

**Précision d'arrêt (T03) : respectée mais avec peu de marge.** Sur 12 arrivées mesurées avec le réglage
final, erreur réelle de 0,2 à 11,5 cm, **une hors critère** (table_2 : 11,5 cm). Réglages :
`xy_goal_tolerance` 0,06 m (contrôlé sur l'estimée AMCL) et AMCL resserré pour la simulation (bruits
d'odométrie 0,05, `sigma_hit` 0,05 : écart-type AMCL 3–5 cm au lieu de 10–12 cm). L'erreur restante vient
surtout de la **carte SLAM** : écart moyen de 3 cm à la géométrie réelle, mais 10 cm au 95e centile (murs
ouest/est décalés de 5 à 10 cm ; LiDAR limité à ±68° vers l'avant). Une carte à 2,5 cm n'est pas meilleure
(3,0 / 9,3 cm). L'orientation finale est à 3–8° (tolérance Nav2 5° + erreur AMCL).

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
