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
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def _gazebo(context):
    gz_share = get_package_share_directory('restaurant_robot_gazebo')
    world = LaunchConfiguration('world').perform(context)
    world_file = os.path.join(gz_share, 'worlds', f'{world}.world')
    gui = LaunchConfiguration('gui').perform(context).lower() in ('true', '1')
    verbose = LaunchConfiguration('verbose').perform(context)
    # -r : demarre la simulation ; -s : serveur seul (sans fenetre)
    gz_args = f"-r -v {verbose} {'' if gui else '-s '}{world_file}"
    # gz_arret_sortie : fermer tout le launch quand Gazebo se ferme (defaut). Le launch de mission le met
    # a false : il emet deja son propre Shutdown, et un second Shutdown (Gazebo qui sort sur SIGINT)
    # fait echouer launch_ros ("Cannot shutdown a ROS adapter that is not running" -> code de sortie 1).
    arret = LaunchConfiguration('gz_arret_sortie', default='true').perform(context)
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': arret}.items())]


def generate_launch_description():
    gz_share = get_package_share_directory('restaurant_robot_gazebo')
    desc_share = get_package_share_directory('restaurant_robot_description')
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(gz_share, 'config', 'pont_ros_gz.yaml'),
                               'use_sim_time': True}])
    # Nuages de points des cameras de profondeur, calcules cote ROS a partir de l'image de profondeur
    # (depth_image_proc, comme sur le robot reel) : /<camera>/depth/image_raw + /<camera>/depth/camera_info
    # -> /<camera>/points (repere <camera>_optical_frame). Le nuage Gazebo n'est pas relie : Gazebo ne le
    # calcule donc pas (economie CPU), et son repere serait faux (convention X devant, repere optique annonce).
    nuages = ComposableNodeContainer(
        name='conteneur_nuages', namespace='', package='rclcpp_components', executable='component_container',
        output='screen', parameters=[{'use_sim_time': True}],
        composable_node_descriptions=[
            ComposableNode(package='depth_image_proc', plugin='depth_image_proc::PointCloudXyzNode',
                           name=f'nuage_{cam}', parameters=[{'use_sim_time': True}],
                           remappings=[('image_rect', f'/{cam}/depth/image_raw'),
                                       ('camera_info', f'/{cam}/depth/camera_info'),
                                       ('points', f'/{cam}/points')])
            for cam in ('camera_front', 'camera_down')])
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
