cmake_minimum_required(VERSION 3.8)
project(restaurant_robot_gazebo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

install(DIRECTORY worlds models launch config
  DESTINATION share/${PROJECT_NAME})

# Relais de repere des nuages de points des cameras simulees (C++ : nuages de ~2,4 Mo a 10 Hz)
add_executable(nuage_repere_relais src/nuage_repere_relais.cpp)
target_compile_features(nuage_repere_relais PUBLIC cxx_std_17)
target_link_libraries(nuage_repere_relais rclcpp::rclcpp ${sensor_msgs_TARGETS})
install(TARGETS nuage_repere_relais DESTINATION lib/${PROJECT_NAME})

ament_package()
