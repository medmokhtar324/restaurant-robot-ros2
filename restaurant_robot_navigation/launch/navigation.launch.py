"""Navigation autonome du robot serveur REV-B (ROS 2 Jazzy, Nav2), a lancer APRES la simulation.

Mode 1 - cartographie + navigation (slam_toolbox) :
    ros2 launch restaurant_robot_navigation navigation.launch.py slam:=true
Mode 2 - localisation sur une carte enregistree (map_server + AMCL) :
    ros2 launch restaurant_robot_navigation navigation.launch.py slam:=false world:=validation
    (carte par defaut : maps/<world>.yaml ; autre carte : map:=/chemin/carte.yaml)

Repere "map" = repere du monde Gazebo. slam_toolbox place la carte a la pose de depart du robot : la
carte enregistree est ensuite recalee dans le repere du monde (champ origin du .yaml decale de la pose
d'apparition, cap nul). AMCL est initialise a la pose d'apparition du monde (poses_apparition.yaml).
Chaine de commande : controller_server -> cmd_vel_nav -> velocity_smoother -> /cmd_vel.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import yaml
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def _amcl(context, params):
    """AMCL initialise a la pose d'apparition du monde choisi."""
    world = LaunchConfiguration('world').perform(context)
    with open(os.path.join(get_package_share_directory('restaurant_robot_gazebo'), 'config',
                           'poses_apparition.yaml')) as f:
        p = yaml.safe_load(f).get(world, {'x': 0.0, 'y': 0.0, 'yaw': 0.0})
    pose = {'x': float(p['x']), 'y': float(p['y']), 'z': 0.0, 'yaw': float(p['yaw'])}
    return [Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                 parameters=[params, {'use_sim_time': True, 'initial_pose': pose}])]


def generate_launch_description():
    nav_share = get_package_share_directory('restaurant_robot_navigation')
    params = os.path.join(nav_share, 'config', 'nav2_params.yaml')
    slam_params = os.path.join(nav_share, 'config', 'slam_toolbox_cartographie.yaml')
    slam = LaunchConfiguration('slam')
    sim = {'use_sim_time': True}

    # --- Localisation ---
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': slam_params, 'use_sim_time': 'true'}.items(),
        condition=IfCondition(slam))

    localisation_amcl = GroupAction(condition=UnlessCondition(slam), actions=[
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[params, sim, {'yaml_filename': LaunchConfiguration('map')}]),
        OpaqueFunction(function=_amcl, args=[params]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localisation', output='screen',
             parameters=[sim, {'autostart': True, 'node_names': ['map_server', 'amcl']}]),
    ])

    # --- Navigation ---
    nav_nodes = ['controller_server', 'planner_server', 'behavior_server',
                 'velocity_smoother', 'bt_navigator', 'waypoint_follower']
    navigation = GroupAction(actions=[
        Node(package='nav2_controller', executable='controller_server', name='controller_server', output='screen',
             parameters=[params, sim], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=[params, sim]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', output='screen',
             parameters=[params, sim], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             output='screen', parameters=[params, sim],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen',
             parameters=[params, sim]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower', name='waypoint_follower',
             output='screen', parameters=[params, sim]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[sim, {'autostart': True, 'node_names': nav_nodes}]),
    ])

    rviz = Node(package='rviz2', executable='rviz2', output='screen', parameters=[sim],
                arguments=['-d', os.path.join(nav_share, 'rviz', 'navigation.rviz')],
                condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='true',
                              description='true : slam_toolbox ; false : map_server + AMCL'),
        DeclareLaunchArgument('world', default_value='validation',
                              description='Monde simule (validation | restaurant) : choisit la carte par defaut'),
        DeclareLaunchArgument('map',
                              default_value=PathJoinSubstitution([nav_share, 'maps',
                                                                  [LaunchConfiguration('world'), '.yaml']]),
                              description='Carte (.yaml) pour slam:=false (defaut : maps/<world>.yaml)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Ouvrir RViz 2 (navigation)'),
        slam_toolbox, localisation_amcl, navigation, rviz,
    ])
