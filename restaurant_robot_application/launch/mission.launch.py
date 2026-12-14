"""MISSION DE SERVICE complete : simulation + Nav2 sur carte (AMCL) + visite des tables + retour a la base.

    ros2 launch restaurant_robot_application mission.launch.py
    ros2 launch restaurant_robot_application mission.launch.py ordre:="[table_3_cylindre, table_1_boite_nord_est]" pause:=5.0
    ros2 launch restaurant_robot_application mission.launch.py map:=$HOME/ros2_ws/src/restaurant_robot_navigation/maps/validation_reference.yaml
    ros2 launch restaurant_robot_application mission.launch.py gui:=false rviz:=false arret_fin:=true   # essai sans fenetres

La carte (restaurant_robot_navigation/maps/<world>.yaml) et les points de service
(restaurant_robot_gazebo/config/points_<world>.yaml) sont choisis par world:=.
Le noeud de mission attend lui-meme que Nav2 soit actif ; resultats en CSV dans ~/ros2_ws/resultats/.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration('world')
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('restaurant_robot_bringup'), 'launch', 'simulation.launch.py'])),
        launch_arguments={'world': world, 'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                          'nav': 'true', 'slam': 'false', 'map': LaunchConfiguration('map'),
                          # avec arret_fin, un seul Shutdown (celui de la mission) : voir monde.launch.py
                          'gz_arret_sortie': PythonExpression(
                              ["'false' if '", LaunchConfiguration('arret_fin'), "'.lower() == 'true' else 'true'"])}.items())

    mission = Node(
        package='restaurant_robot_application', executable='mission_tables.py', name='mission_tables',
        output='screen', emulate_tty=True,
        parameters=[{'use_sim_time': True, 'monde': world,
                     'ordre': ParameterValue(LaunchConfiguration('ordre'), value_type=list[str]),
                     'pause': ParameterValue(LaunchConfiguration('pause'), value_type=float),
                     'tentatives': ParameterValue(LaunchConfiguration('tentatives'), value_type=int),
                     'csv': LaunchConfiguration('csv')}])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='validation', description='validation | restaurant'),
        DeclareLaunchArgument('map', default_value=PathJoinSubstitution(
                                  [FindPackageShare('restaurant_robot_navigation'), 'maps', [world, '.yaml']]),
                              description='Carte .yaml (defaut maps/<world>.yaml ; ex. maps/validation_reference.yaml)'),
        DeclareLaunchArgument('gui', default_value='true', description='Fenetre Gazebo'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz 2 (vue navigation)'),
        DeclareLaunchArgument('ordre', default_value="['']",
                              description="Tables dans l'ordre, ex. \"[table_3_cylindre, table_1_boite_nord_est]\" ; "
                                          "vide = ordre du fichier"),
        DeclareLaunchArgument('pause', default_value='3.0', description='Arret a chaque table (s)'),
        DeclareLaunchArgument('tentatives', default_value='2', description='Essais par table (2 = 1 nouvelle tentative)'),
        DeclareLaunchArgument('csv', default_value='', description='Fichier de resultats (defaut ~/ros2_ws/resultats/mission_<date>.csv)'),
        DeclareLaunchArgument('lidar_360', default_value='false', description='Essai LiDAR 360 deg'),
        DeclareLaunchArgument('arret_fin', default_value='false', description='Tout arreter a la fin de la mission'),
        simulation,
        # Nav2 est lance 15 s apres la simulation ; le noeud attend ensuite qu'il soit actif
        TimerAction(period=20.0, actions=[mission]),
        RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=[EmitEvent(event=Shutdown(reason='mission terminee'))]),
                             condition=IfCondition(LaunchConfiguration('arret_fin'))),
    ])
