"""SIMULATION COMPLETE du robot serveur REV-B (ROS 2 Jazzy + Gazebo Harmonic), en une commande :

    ros2 launch restaurant_robot_bringup simulation.launch.py                       # monde de validation
    ros2 launch restaurant_robot_bringup simulation.launch.py world:=restaurant
    ros2 launch restaurant_robot_bringup simulation.launch.py world:=restaurant nav:=true   # + slam_toolbox + Nav2
    ros2 launch restaurant_robot_bringup simulation.launch.py nav:=true slam:=false        # + carte maps/validation.yaml, AMCL, Nav2
    ros2 launch restaurant_robot_bringup simulation.launch.py gui:=false rviz:=false        # sans fenetres

Enchaine : Gazebo Harmonic + monde + pont ros_gz -> robot_state_publisher + apparition du robot ->
joint_state_broadcaster, diff_drive_controller, relais /cmd_vel -> RViz 2 ; option nav:=true :
navigation (slam_toolbox ou carte + AMCL, puis Nav2) lancee 15 s apres, avec sa propre vue RViz 2.
Commande : /cmd_vel (geometry_msgs/Twist). Odometrie : /odom. TF : odom -> base_footprint -> base_link.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(pkg, file, args, **kw):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(pkg), 'launch', file])),
        launch_arguments=args.items(), **kw)


def _est_spawner_diff_drive(action):
    """Vrai pour le processus 'spawner diff_drive_controller' (lance par controllers.launch.py)."""
    try:
        return 'diff_drive_controller' in action.process_details['cmd']
    except (AttributeError, KeyError, TypeError):
        return False


def generate_launch_description():
    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')
    nav = LaunchConfiguration('nav')

    # RViz "simulation" (repere odom) seulement si la navigation n'est pas lancee.
    # Il demarre quand le spawner du diff_drive_controller a fini (controleur actif) : le TF
    # odom -> base_footprint existe alors deja, ce qui evite au demarrage le message
    # "Message Filter dropping message: frame 'lidar_link' ... earlier than all the data in the transform cache"
    # (course entre le premier /scan et le premier TF de l'odometrie ; use_sim_time est deja actif partout).
    # +3 s : avec les cameras, les premiers /scan arrivent en retard le temps que le rendu se stabilise.
    rviz_sim = Node(package='rviz2', executable='rviz2', output='screen',
                    condition=IfCondition(PythonExpression(["'", rviz, "' == 'true' and '", nav, "' != 'true'"])),
                    arguments=['-d', PathJoinSubstitution([FindPackageShare('restaurant_robot_bringup'), 'config', 'simulation.rviz'])],
                    parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='validation', description='validation | restaurant'),
        DeclareLaunchArgument('gui', default_value='true', description='Fenetre Gazebo'),
        DeclareLaunchArgument('rviz', default_value='true', description='Ouvrir RViz 2'),
        DeclareLaunchArgument('nav', default_value='false', description='Lancer aussi Nav2'),
        DeclareLaunchArgument('lidar_360', default_value='false',
                              description='Essai LiDAR 360 deg (defaut : champ CAO +/-68 deg)'),
        DeclareLaunchArgument('slam', default_value='true',
                              description='Avec nav:=true : true = slam_toolbox ; false = carte maps/<world>.yaml + AMCL'),
        DeclareLaunchArgument('map', default_value=PathJoinSubstitution(
                                  [FindPackageShare('restaurant_robot_navigation'), 'maps', [world, '.yaml']]),
                              description='Avec slam:=false : carte .yaml (defaut maps/<world>.yaml)'),

        _include('restaurant_robot_gazebo', 'monde.launch.py', {'world': world, 'gui': LaunchConfiguration('gui')}),
        _include('restaurant_robot_gazebo', 'spawn_robot.launch.py', {'world': world}),
        # Les spawners attendent (60 s max) le controller_manager du plugin gz_ros2_control
        _include('restaurant_robot_control', 'controllers.launch.py', {}),

        RegisterEventHandler(OnProcessExit(target_action=_est_spawner_diff_drive,
                                          on_exit=[TimerAction(period=3.0, actions=[rviz_sim])])),

        TimerAction(period=15.0, actions=[
            _include('restaurant_robot_navigation', 'navigation.launch.py', {'slam': LaunchConfiguration('slam'), 'rviz': rviz, 'world': world,
                                                                   'map': LaunchConfiguration('map')},
                     condition=IfCondition(nav))]),
    ])
