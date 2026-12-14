"""Publie le modele (robot_state_publisher, temps simule) et fait apparaitre le robot dans
Gazebo Harmonic (ros_gz_sim create). Pose d'apparition : config/poses_apparition.yaml.

    ros2 launch restaurant_robot_gazebo spawn_robot.launch.py world:=validation
"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _nodes(context):
    world = LaunchConfiguration('world').perform(context)
    gz_share = get_package_share_directory('restaurant_robot_gazebo')
    with open(os.path.join(gz_share, 'config', 'poses_apparition.yaml')) as f:
        pose = yaml.safe_load(f).get(world, {'x': 0.0, 'y': 0.0, 'z': 0.01, 'yaw': 0.0})

    xacro_file = os.path.join(get_package_share_directory('restaurant_robot_description'),
                              'urdf', 'restaurant_robot.urdf.xacro')
    controllers = os.path.join(get_package_share_directory('restaurant_robot_control'),
                               'config', 'diff_drive_controllers.yaml')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' sim:=true', ' controllers_file:=', controllers,
                 ' lidar_360:=', LaunchConfiguration('lidar_360', default='false')]),
        value_type=str)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', world, '-topic', 'robot_description', '-name', 'restaurant_robot',
                            '-x', str(pose['x']), '-y', str(pose['y']), '-z', str(pose['z']),
                            '-Y', str(pose['yaw'])])
    return [rsp, spawn]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='validation',
                              description='Monde (validation | restaurant) : pose d\'apparition'),
        OpaqueFunction(function=_nodes),
    ])
