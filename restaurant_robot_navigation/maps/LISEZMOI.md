# Cartes

Enregistrer une carte après la cartographie (`navigation.launch.py slam:=true`) :

    ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/restaurant_robot_navigation/maps/restaurant

Cela crée `restaurant.pgm` + `restaurant.yaml`. Recompiler (`colcon build --symlink-install`), puis
relancer en localisation : `navigation.launch.py slam:=false`.
