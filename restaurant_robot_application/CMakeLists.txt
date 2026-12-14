cmake_minimum_required(VERSION 3.8)
project(restaurant_robot_application)

find_package(ament_cmake REQUIRED)

# Scripts executables : ros2 run restaurant_robot_application <script>.py
install(PROGRAMS
  scripts/essais_validation.py
  scripts/mission_tables.py
  DESTINATION lib/${PROJECT_NAME})

# Launch : mission de service complete (simulation + Nav2 + mission)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
