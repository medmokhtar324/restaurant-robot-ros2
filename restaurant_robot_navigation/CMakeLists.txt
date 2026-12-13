cmake_minimum_required(VERSION 3.8)
project(restaurant_robot_navigation)

find_package(ament_cmake REQUIRED)

# config/ : parametres Nav2 et slam_toolbox ; maps/ : cartes enregistrees ; rviz/ : vue navigation
install(DIRECTORY config maps launch rviz
  DESTINATION share/${PROJECT_NAME})

ament_package()
