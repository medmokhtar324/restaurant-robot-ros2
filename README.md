# Robot serveur autonome REV-B : simulation (ROS 2 Jazzy + Gazebo Harmonic)

Stage NEXOR Robotics / ENISO : étude, conception et simulation d'un robot serveur autonome pour la
restauration intelligente.

![Mission de service dans le monde restaurant (RViz, accéléré ×6)](assets/demo.gif)

*Mission complète dans le monde restaurant : 4 tables puis retour à la station, vue RViz accélérée ×6
(environ 3 min réelles). On y voit la carte SLAM, les costmaps globale et locale, le scan LiDAR à ±68°,
les nuages des deux caméras de profondeur et le chemin planifié.*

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
`maps/validation.yaml` et `maps/restaurant.yaml` (SLAM), `maps/validation_reference.yaml` et
`maps/restaurant_reference.yaml` (références calculées depuis le SDF). Points de service (tables) :
`restaurant_robot_gazebo/config/points_<world>.yaml`.

Carte SLAM du restaurant comparée à sa référence : écart des cellules occupées moyen 2,1 cm, 95 % 5 cm,
max 10 cm (même mesure pour validation : 4,0 / 15 / 20 cm). Le fond de la cuisine n'est pas parcouru :
c'est un couloir de 2,5 × 10 m où le recalage, avec un LiDAR à ±68°, déformait la carte (premier essai).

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

![Banc d'essai des nuages de points](docs/images/banc_nuages.png)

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

Mission complète du monde **restaurant** (14 × 10 m, cuisine, 9 tables avec chaises, 4 tables servies ;
`world:=restaurant`, carte `maps/restaurant.yaml`). Mission 1, puis mission 2 entre parenthèses :

| But | Résultat | Essais | Durée (s) | Distance (m) | Erreur (cm) | Erreur (°) | T03 (< 10 cm) |
|---|---|---|---|---|---|---|---|
| livraison_1_table_1 | succès | 1 | 13,4 (13,2) | 4,82 | 7,3 (7,6) | 4,4 (2,4) | OK |
| livraison_2_table_5 | succès | 1 | 14,2 (13,5) | 4,14 | 3,8 (3,7) | 4,6 (4,0) | OK |
| livraison_3_table_7 | succès | 1 | 13,4 (13,0) | 4,18 | 5,6 (6,5) | 4,8 (4,2) | OK |
| livraison_4_table_9 | succès | 1 | 29,6 (30,3) | 5,94 | 4,4 (4,2) | 3,8 (4,1) | OK |
| station_depart (retour) | succès | 1 | 40,6 (33,1) | 9,50 | 7,3 (8,2) | 4,2 (2,5) | OK |
| **Total** | **5/5 (5/5)** | | **125,7 (117,5)** (temps simulé) | **28,58** | | | |

Erreur moyenne 5,9 cm (max 8,2 cm), T03 respecté 10/10. Deux missions supplémentaires (enregistrement du
GIF et de la trajectoire) ont aussi atteint 5/5 : sur les 4 missions, 20/20 arrivées, erreur moyenne
6,0 cm, max 9,2 cm, T03 respecté 20/20. Le repère `map` est le repère du monde : la carte
SLAM, construite à partir de la pose d'apparition (−6,15 ; 0), est recalée (origine du `.yaml` décalée de
−6,15 m), et AMCL est initialisé à la pose d'apparition du monde (`poses_apparition.yaml`).

![Erreur d'arrivée par but (vérité terrain) et seuil T03](docs/images/erreurs_arrivee.png)

Gestion d'échec vérifiée (table placée dans un obstacle) : refusée deux fois par Nav2, ignorée, la mission
continue puis revient à la base.

**Précision d'arrêt (T03) : non garantie.** Réglages : `xy_goal_tolerance` 0,06 m (contrôlé sur l'estimée
AMCL) et AMCL resserré pour la simulation (bruits d'odométrie 0,05, `sigma_hit` 0,05). L'orientation finale
est à 3–8° (tolérance Nav2 5° + erreur AMCL).

### Comparatif : carte SLAM / carte de référence parfaite

La carte de référence `maps/validation_reference.yaml` est calculée à partir de la géométrie du monde
(`generer_carte_reference.py`, faces exactes à ±4,000 / ±3,000 m). Elle sert à séparer les erreurs de la
carte de celles de la navigation. 3 missions complètes par carte (15 arrivées chacune, même ordre, mêmes
réglages, erreur mesurée sur la vérité terrain) :

| Carte | Buts atteints | Erreur moy. | Médiane | Max | T03 (< 10 cm) | Durée moy. par but |
|---|---|---|---|---|---|---|
| SLAM (`validation.yaml`) | 15/15 | 6,0 cm | 7,2 cm | 11,8 cm | 12/15 | 13,8 s |
| Référence parfaite | 15/15 | **10,6 cm** | 10,1 cm | 17,9 cm | **7/15** | 22,6 s |

| But (3 missions) | SLAM (cm) | Référence (cm) |
|---|---|---|
| table_1_boite_nord_est | 7,2 / 6,8 / 7,6 | 10,1 / 10,9 / 9,7 |
| table_2_boite_sud_ouest | 11,4 / 11,8 / 11,3 | 17,7 / 17,8 / 17,9 |
| table_3_cylindre | 2,1 / 1,7 / 1,5 | 4,8 / 8,2 / 4,9 |
| table_4_coin_sud_est | 8,5 / 8,8 / 8,6 | 12,6 / 12,9 / 13,4 |
| station_depart (retour) | 1,2 / 1,0 / 1,2 | 9,1 / 2,0 / 7,2 |

**Résultat contre-intuitif : la carte parfaite donne de moins bons arrêts que la carte SLAM.** Les erreurs
sont très répétables par table (biais systématique, pas du bruit). Diagnostic mené :

- LiDAR : chacun des 273 rayons comparé à un lancer de rayons sur la géométrie réelle : écart médian
  0,7–0,8 cm (= bruit simulé de 1 cm), aucun décalage angulaire. Horodatage du scan exact (décalage optimal
  0,00 s en rotation à 0,5 rad/s) ; `/odom` aussi (0,00 s).
- AMCL **à l'arrêt** : robot téléporté sur chaque table, AMCL initialisé sur la vraie pose, 20 mises à jour
  sans mouvement : dérive de 0,8 à 1,8 cm (5 cm à table_2, géométrie peu contraignante : face à une boîte
  et un mur). Le filtre et la carte sont donc cohérents.
- AMCL **pendant la navigation** : écart localisation/réel de 5 à 14 cm à l'arrivée, avec trois réglages
  différents (alpha 0,05–0,2, `sigma_hit` 0,05–0,2, 60 ou 120 rayons) : mêmes erreurs aux mêmes tables.
  Des mises à jour forcées à l'arrêt ne les corrigent pas (filtre convergé sur une pose décalée).

L'erreur se forme donc **pendant le déplacement**, et la carte SLAM — construite à partir des mêmes scans
en mouvement — la compense en partie. **Cause racine non identifiée à ce stade.** Pistes : horodatage de
la TF `odom → base_footprint` (non mesuré), modèle de mouvement d'AMCL face aux rotations sur place,
localisation par recalage de scans (`slam_toolbox` en mode localisation) à la place d'AMCL.

### Essai : LiDAR 360° (recommandation matérielle)

```bash
ros2 launch restaurant_robot_application mission.launch.py lidar_360:=true   # défaut false : champ CAO ±68°
```

`lidar_360:=true` simule un LiDAR 360° de même portée maximale (12 m), même bruit (1 cm), même fréquence
(10 Hz) et même résolution (0,5°, soit 720 rayons). Sa portée minimale passe à 0,55 m : c'est le plan de
coupe proche du `gpu_lidar`, qui rend transparent le robot lui-même (coque touchée à 0,10–0,31 m hors
±69°, arrière du châssis jusqu'à 0,53 m). Le cas simulé est donc celui d'un LiDAR 360° dégagé (coque ouverte
ou capteur en hauteur). Ce choix de portée minimale (0,55 m, mode 360° uniquement) est validé : il se
justifie par la coque et par l'arrière du châssis, que le LiDAR touche jusqu'à 0,53 m. Vérifié : 720 rayons valides, mur arrière vu à 4,17 m (réel 4,2 m). Les cartes
sont les mêmes (construites à ±68°).

Monde validation : 3 missions par cas (15 arrivées chacune), mêmes réglages, erreur sur la vérité terrain.

| LiDAR | Carte | Buts | Erreur moy. | Médiane | Max | T03 (< 10 cm) | Durée moy. par but |
|---|---|---|---|---|---|---|---|
| ±68° (CAO) | SLAM | 15/15 | 6,0 cm | 7,2 cm | 11,8 cm | 12/15 | 13,8 s |
| 360° | SLAM | 15/15 | 6,1 cm | 6,3 cm | 10,7 cm | 11/15 | 14,1 s |
| ±68° (CAO) | référence | 15/15 | 10,6 cm | 10,1 cm | 17,9 cm | 7/15 | 22,6 s |
| 360° | référence | 15/15 | **8,7 cm** | 7,4 cm | **13,4 cm** | **9/15** | **13,6 s** |

| But, référence, 3 missions | ±68° (cm) | 360° (cm) |
|---|---|---|
| table_1_boite_nord_est | 10,1 / 10,9 / 9,7 | 7,3 / 6,4 / 6,3 |
| table_2_boite_sud_ouest | 17,7 / 17,8 / 17,9 | 13,4 / 12,5 / 12,2 |
| table_3_cylindre | 4,8 / 8,2 / 4,9 | 6,8 / 6,6 / 7,4 |
| table_4_coin_sud_est | 12,6 / 12,9 / 13,4 | 10,3 / 10,4 / 11,0 |
| station_depart (retour) | 9,1 / 2,0 / 7,2 | 6,5 / 8,2 / 5,2 |

![Erreur d'arrivée selon le champ du LiDAR et la carte](docs/images/lidar_68_360.png)

**Problème d'observabilité.** À ±68°, devant une table, le LiDAR ne voit souvent qu'une ou deux surfaces
(par exemple table_2 : une boîte et un pan de mur). La pose n'est alors contrainte que dans certaines
directions : le long d'une surface vue de face, ou en rotation, AMCL n'a presque aucune information, et les
erreurs accumulées pendant les rotations sur place ne sont pas corrigées. À 360°, les quatre murs restent
visibles en permanence, ce qui contraint les trois degrés de liberté. Le LiDAR arrière permettrait aussi de
cartographier les couloirs étroits (cuisine du restaurant, déformée à ±68°) et de surveiller l'arrière pour
la marche arrière (aujourd'hui désactivée).

**Résultats.**
- Avec la carte parfaite, le 360° réduit l'erreur moyenne de 18 % (10,6 → 8,7 cm), l'erreur maximale de
  25 % (17,9 → 13,4 cm) et la durée par but de 40 % (22,6 → 13,6 s : moins d'hésitations à l'arrivée).
- Avec la carte SLAM, construite à ±68° et qui compense déjà le biais, il n'y a pas de gain mesurable.
- Le biais systématique par table demeure (table_2 : 12 à 13 cm) : le champ de vision n'en est qu'une
  partie de la cause.

**Recommandation pour le robot réel.** Viser un champ LiDAR d'au moins 270°, idéalement 360°. Deux
solutions :
- élargir l'ouverture de la coque au niveau du LiDAR (portique RS-123) ;
- ajouter un 2ᵉ LiDAR 2D vers l'arrière (≥ 180°), fusionné avec le premier (par exemple par
  un nœud de fusion des deux scans en un seul `/scan`).

Le gain attendu porte sur la robustesse de la localisation, la cartographie des couloirs et la sécurité
vers l'arrière. Il ne suffit pas pour T03 (max 13,4 cm > 10 cm) : l'approche finale par marqueur ArUco
(voir Perspectives) reste nécessaire.

### Essai : cartographie plus lente avec plus de fermetures de boucle (non retenu)

Parcours d'exploration fait deux fois à 0,15 m/s et 0,3 rad/s, au lieu d'une fois à 0,25 m/s et 0,5 rad/s
(20 points sur 20 atteints en 660 s). Réglages slam_toolbox modifiés :

- seuils `minimum_travel_distance` et `minimum_travel_heading` à 0,1 ;
- `loop_search_maximum_distance` à 4,0 ;
- `loop_match_minimum_chain_size` à 6 ;
- réponses minimales de fermeture de boucle à 0,30 / 0,40.

Résultat comparé à la géométrie du SDF :

| Carte | Écart moyen | 95 % | Max | Murs intérieurs (réel ±4,0 / ±3,0 m) |
|---|---|---|---|---|
| `validation` (actuelle) | 3,1 cm | 9,8 cm | 14,8 cm | à ~3 cm près |
| cartographie lente | 8,4 cm | 28,4 cm | 48,4 cm | +3,86 / −3,74 / +2,83 / −2,62 m |

La carte lente est nettement moins bonne : les fermetures de boucle plus permissives ont introduit de
fausses corrections et resserré la salle. **On garde la carte actuelle et les réglages slam_toolbox
d'origine.** Seul le script d'exploration garde ses nouveaux paramètres (`v_lin`, `v_ang`, `passages`,
avec les anciennes valeurs par défaut). Une carte à 2,5 cm de résolution n'était pas meilleure non plus
(3,0 / 9,3 / 13,0 cm).

## Modèle physique des roues

Les roues motrices ont pour **collision une sphère R75** ; le visuel reste le maillage CAO de la roue
D150×40 (`restaurant_robot_description/xacro/roues.xacro`). Avec la physique DART, une collision
cylindrique touche le sol par les arêtes extérieures de la bande de roulement : la voie effective devient
~0,46 m au lieu de 0,42 m et l'odométrie surestime les rotations d'environ 9 %, ce qui fait échouer le
SLAM (carte tournée, murs en double). Erreur de cap mesurée sur un tour sur place : **31,6° avec le
cylindre, 0,26° avec la sphère** (ligne droite exacte dans les deux cas). L'essai 5 de
`essais_validation.py` vérifie désormais l'écart odométrie / réel en rotation (< 2 %).

![Erreur de cap odométrie par tour : cylindre / sphère](docs/images/odometrie_rotation.png)

Sur le robot réel, un écart de voie analogue (pneus larges, déformation) se corrige par
`wheel_separation_multiplier` dans `diff_drive_controllers.yaml`, après étalonnage.

## Limites connues

- **Plateaux de table (obstacles en hauteur) : couverture partielle.** Le LiDAR (z = 0,165 m) ne voit que
  les pieds de table. La caméra avant (z = 0,21 m, champ vertical ±33°) voit un plateau à 0,75 m de haut
  seulement à partir d'environ 0,85 m de distance : le `VoxelLayer` le marque alors (vérifié), mais il
  sort du champ quand le robot s'en approche (il reste mémorisé dans la costmap tant qu'aucun rayon ne
  l'efface). Au-dessus de ~1 m (tête du robot à 1,29 m), rien n'est vu de près. À compléter plus tard :
  caméra haute inclinée vers le bas (par exemple à l'emplacement de la caméra RGB RS-216, z = 1,055 m).
- **LiDAR aveugle vers l'arrière et sur les côtés** (champ ±68°, imposé par la coque ; voir l'essai LiDAR 360°) : marche arrière
  désactivée dans Nav2.
- **Machine sans GPU** (rendu logiciel) : caméras limitées à 160×120 à 10 Hz (voir le banc d'essai ci-dessus).
  La simulation tourne à environ 1,0× le temps réel sans RViz, et un peu moins avec RViz ou la fenêtre Gazebo.

## Rapport

Brouillon du chapitre « Simulation et validation » du rapport de stage : [docs/rapport_simulation.md](docs/rapport_simulation.md).

## Perspectives

**Approche finale par marqueur ArUco (non codée).** Nav2 + AMCL amène le robot à 5–12 cm de la table,
ce qui ne garantit pas T03 (±10 cm). Piste retenue pour la précision d'arrêt :

1. Placer un marqueur ArUco de taille connue sur chaque table (ou sur son pied, à hauteur de caméra),
   avec un identifiant par table.
2. Nav2 amène le robot à un point d'approche, à environ 0,5–0,8 m devant le marqueur.
3. Un nœud de vision (OpenCV `cv2.aruco`, image couleur de la caméra avant) estime la pose du marqueur
   dans `base_footprint`, puis un asservissement visuel simple (contrôleur proportionnel sur la distance
   et l'angle) fait les derniers centimètres à basse vitesse et s'arrête à la pose cible.
4. Contrôle par la vérité terrain en simulation : erreur visée < 3 cm et < 3°, indépendante de la carte.

Prérequis : relier le flux couleur de la caméra avant (le capteur `rgbd_camera` le produit, mais seule la
profondeur passe aujourd'hui par le pont ROS–Gazebo), la texture
du marqueur dans le monde Gazebo, et la calibration intrinsèque (fournie par `camera_info`).
