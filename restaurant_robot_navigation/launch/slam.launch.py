"""CARTOGRAPHIE (slam_toolbox, mode mapping) du robot serveur REV-B, a lancer APRES la simulation :

    ros2 launch restaurant_robot_bringup simulation.launch.py gui:=false rviz:=false
    ros2 launch restaurant_robot_navigation slam.launch.py
    # deplacer le robot : teleop_twist_keyboard, ou le parcours automatique du monde validation :
    ros2 run restaurant_robot_navigation exploration_cartographie.py
    # enregistrer la carte :
    ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/restaurant_robot_navigation/maps/validation

Capteur : LiDAR simule /scan (champ +/-68 deg vers l'avant, portee 12 m). Le repere "map" est place
a la pose de depart du robot ; dans le monde validation (apparition en 0,0,0) il coincide avec le
repere du monde Gazebo.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory('restaurant_robot_navigation')
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': os.path.join(nav_share, 'config', 'slam_toolbox_cartographie.yaml'),
                          'use_sim_time': 'true'}.items())
    rviz = Node(package='rviz2', executable='rviz2', output='screen', parameters=[{'use_sim_time': True}],
                arguments=['-d', os.path.join(nav_share, 'rviz', 'navigation.rviz')],
                condition=IfCondition(LaunchConfiguration('rviz')))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Ouvrir RViz 2 (vue carte)'),
        slam_toolbox,
        rviz,
    ])
