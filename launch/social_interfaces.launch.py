import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('social_interfaces')
    default_params = os.path.join(pkg_share, 'config', 'social_interfaces.yaml')
    default_bt = os.path.join(pkg_share, 'behavior_trees', 'default_sim_tree.xml')
    default_audio_catalog = os.path.join(pkg_share, 'config', 'audio_catalog.yaml')
    default_care_catalog = os.path.join(pkg_share, 'config', 'care_signs.yaml')
    default_sounds_dir = os.path.join(pkg_share, 'sounds', 'compiled')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    bt_xml_file = LaunchConfiguration('bt_xml_file')
    audio_driver = LaunchConfiguration('audio_driver')
    enable_groot2 = LaunchConfiguration('enable_groot2')

    audio_node = Node(
        package='social_interfaces',
        executable='audio_interface_node',
        name='audio_interface_node',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'audio_driver': audio_driver,
                'catalog_file': default_audio_catalog,
                'sounds_dir': default_sounds_dir,
            },
        ],
    )

    sim_node = Node(
        package='social_interfaces',
        executable='social_interface_manager_node',
        name='social_interface_manager_node',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'bt_xml_file': bt_xml_file,
                'care_catalog_file': default_care_catalog,
                'enable_groot2': enable_groot2,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use simulation clock'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Path to social_interfaces YAML parameters'),
        DeclareLaunchArgument('bt_xml_file', default_value=default_bt,
                              description='Path to SIM BehaviorTree XML (BT.CPP v4)'),
        DeclareLaunchArgument('audio_driver', default_value='auto',
                              description='SDL2 audio driver (auto|pulseaudio|pipewire|dummy)'),
        DeclareLaunchArgument('enable_groot2', default_value='false',
                              description='Enable Groot2 live BT monitor publisher'),
        audio_node,
        sim_node,
    ])

