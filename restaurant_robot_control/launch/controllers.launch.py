"""Demarre les controleurs dans le controller_manager cree par Gazebo (gz_ros2_control) :
  1. joint_state_broadcaster  -> /joint_states (roues + suspensions)
  2. diff_drive_controller    -> TF odom -> base_footprint
  3. cmd_vel_relais           -> /cmd_vel (Twist) vers le controleur, /odom
Le diff_drive_controller n'est lance qu'une fois le joint_state_broadcaster actif.
"""
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster',
                          '--controller-manager', '/controller_manager',
                          '--controller-manager-timeout', '60'],
               parameters=[{'use_sim_time': True}], output='screen')
    diff = Node(package='controller_manager', executable='spawner',
                arguments=['diff_drive_controller',
                           '--controller-manager', '/controller_manager',
                           '--controller-manager-timeout', '60'],
                parameters=[{'use_sim_time': True}], output='screen')
    relais = Node(package='restaurant_robot_control', executable='cmd_vel_relais.py', output='screen')
    return LaunchDescription([
        jsb,
        relais,
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[diff])),
    ])
