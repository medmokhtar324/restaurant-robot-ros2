"""Lance Gazebo Harmonic (gz sim) avec un monde du package, et le pont ros_gz_bridge
(/clock, /scan, /ground_truth/odom, cameras de profondeur).

    ros2 launch restaurant_robot_gazebo monde.launch.py world:=validation
    ros2 launch restaurant_robot_gazebo monde.launch.py world:=restaurant gui:=false
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _gazebo(context):
    gz_share = get_package_share_directory('restaurant_robot_gazebo')
    world = LaunchConfiguration('world').perform(context)
    world_file = os.path.join(gz_share, 'worlds', f'{world}.world')
    gui = LaunchConfiguration('gui').perform(context).lower() in ('true', '1')
    verbose = LaunchConfiguration('verbose').perform(context)
    # -r : demarre la simulation ; -s : serveur seul (sans fenetre)
    gz_args = f"-r -v {verbose} {'' if gui else '-s '}{world_file}"
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    gz_share = get_package_share_directory('restaurant_robot_gazebo')
    desc_share = get_package_share_directory('restaurant_robot_description')
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(gz_share, 'config', 'pont_ros_gz.yaml'),
                               'use_sim_time': True}])
    # Nuages des cameras de profondeur : /<camera>/points_gz -> /<camera>/points (repere <camera>_link)
    nuages = Node(package='restaurant_robot_gazebo', executable='nuage_repere_relais', output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='validation', description='validation | restaurant'),
        DeclareLaunchArgument('gui', default_value='true', description='Afficher la fenetre Gazebo'),
        DeclareLaunchArgument('verbose', default_value='3', description='Niveau de log gz (0-4)'),
        # model://table_carree ... et package://restaurant_robot_description/meshes/... (converti en model://)
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(gz_share, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_share)),
        OpaqueFunction(function=_gazebo),
        bridge,
        nuages,
    ])
