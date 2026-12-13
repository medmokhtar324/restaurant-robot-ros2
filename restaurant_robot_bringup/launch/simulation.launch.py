"""SIMULATION COMPLETE du robot serveur REV-B (ROS 2 Jazzy + Gazebo Harmonic), en une commande :

    ros2 launch restaurant_robot_bringup simulation.launch.py                       # monde de validation
    ros2 launch restaurant_robot_bringup simulation.launch.py world:=restaurant
    ros2 launch restaurant_robot_bringup simulation.launch.py world:=restaurant nav:=true   # + slam_toolbox + Nav2
    ros2 launch restaurant_robot_bringup simulation.launch.py gui:=false rviz:=false        # sans fenetres

Enchaine : Gazebo Harmonic + monde + pont ros_gz -> robot_state_publisher + apparition du robot ->
joint_state_broadcaster, diff_drive_controller, relais /cmd_vel -> RViz 2 ; option nav:=true :
navigation (slam_toolbox + Nav2) lancee 15 s apres, avec sa propre vue RViz 2.
Commande : /cmd_vel (geometry_msgs/Twist). Odometrie : /odom. TF : odom -> base_footprint -> base_link.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(pkg, file, args, **kw):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(pkg), 'launch', file])),
        launch_arguments=args.items(), **kw)


def generate_launch_description():
    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')
    nav = LaunchConfiguration('nav')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='validation', description='validation | restaurant'),
        DeclareLaunchArgument('gui', default_value='true', description='Fenetre Gazebo'),
        DeclareLaunchArgument('rviz', default_value='true', description='Ouvrir RViz 2'),
        DeclareLaunchArgument('nav', default_value='false', description='Lancer aussi slam_toolbox + Nav2'),

        _include('restaurant_robot_gazebo', 'monde.launch.py', {'world': world, 'gui': LaunchConfiguration('gui')}),
        _include('restaurant_robot_gazebo', 'spawn_robot.launch.py', {'world': world}),
        # Les spawners attendent (60 s max) le controller_manager du plugin gz_ros2_control
        _include('restaurant_robot_control', 'controllers.launch.py', {}),

        # RViz "simulation" (repere odom) seulement si la navigation n'est pas lancee
        Node(package='rviz2', executable='rviz2', output='screen',
             condition=IfCondition(PythonExpression(["'", rviz, "' == 'true' and '", nav, "' != 'true'"])),
             arguments=['-d', PathJoinSubstitution([FindPackageShare('restaurant_robot_bringup'), 'config', 'simulation.rviz'])],
             parameters=[{'use_sim_time': True}]),

        TimerAction(period=15.0, actions=[
            _include('restaurant_robot_navigation', 'navigation.launch.py', {'slam': 'true', 'rviz': rviz},
                     condition=IfCondition(nav))]),
    ])
