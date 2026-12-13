cmake_minimum_required(VERSION 3.8)
project(restaurant_robot_description)

find_package(ament_cmake REQUIRED)

# Installation des donnees du modele (tools/ reste dans les sources : chaine de generation hors ROS)
install(DIRECTORY urdf xacro meshes rviz launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
