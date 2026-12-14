# Cartes

Une carte par monde simulé : `navigation.launch.py slam:=false` charge par défaut `maps/<world>.yaml`
(argument `world:=validation | restaurant`, ou `map:=/chemin/carte.yaml` pour une autre carte).

| Carte | Monde | Obtention |
|---|---|---|
| `validation.yaml` / `.pgm` | `validation` (pièce 8 × 6 m, 3 obstacles) | slam_toolbox + parcours `exploration_cartographie.py` |
| `validation_reference.yaml` / `.pgm` | `validation` | calculée depuis le SDF : `ros2 run restaurant_robot_navigation generer_carte_reference.py <monde.world> <sortie>` |
| `restaurant.yaml` / `.pgm` | `restaurant` (salle 14 × 10 m, cuisine, 9 tables) | slam_toolbox + `exploration_cartographie.py -p monde:=restaurant`, origine recalée |
| `restaurant_reference.yaml` / `.pgm` | `restaurant` | calculée depuis le SDF (modèles inclus `model://` compris), `--depart -6.15 0` |

Repère `map` = repère du monde Gazebo. slam_toolbox crée la carte à partir de la pose d'apparition : pour
`restaurant` (apparition en (−6,15 ; 0), cap nul), il faut ajouter −6,15 au x de `origin` dans le `.yaml`
enregistré. AMCL est initialisé à la pose d'apparition du monde (`poses_apparition.yaml`).
Contrôle de `validation` : murs intérieurs mesurés à x = +4,04 / y = ±2,99 m (réels : ±4,0 / ±3,0),
pente des murs < 1°, pas de mur en double.

## Refaire une carte

```bash
ros2 launch restaurant_robot_bringup simulation.launch.py gui:=false rviz:=false   # world:=restaurant
ros2 launch restaurant_robot_navigation slam.launch.py            # rviz:=false pour alléger
ros2 run restaurant_robot_navigation exploration_cartographie.py  # --ros-args -p monde:=restaurant
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/restaurant_robot_navigation/maps/validation
```

Puis `colcon build --symlink-install` (les nouveaux fichiers doivent être installés).

Utiliser une autre carte : `ros2 launch restaurant_robot_application mission.launch.py map:=<chemin>.yaml`
(ou `simulation.launch.py nav:=true slam:=false map:=...`).
