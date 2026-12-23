import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('social_interfaces')
    default_params = os.path.join(pkg_share, 'config', 'social_interfaces.yaml')
    default_bt = os.path.join(pkg_share, 'behavior_trees', 'default_sim_tree.xml')
    default_audio_catalog = os.path.join(pkg_share, 'config', 'audio_catalog.yaml')
    default_led_catalog = os.path.join(pkg_share, 'config', 'led_catalog.yaml')
    default_care_catalog = os.path.join(pkg_share, 'config', 'care_signs.yaml')
    default_sounds_dir = os.path.join(pkg_share, 'sounds', 'compiled')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    bt_xml_file = LaunchConfiguration('bt_xml_file')
    audio_driver = LaunchConfiguration('audio_driver')
    led_passive_mode = LaunchConfiguration('led_passive_mode')
    enable_led_rviz_markers = LaunchConfiguration('enable_led_rviz_markers')
    use_legacy_led_fallback = LaunchConfiguration('use_legacy_led_fallback')
    enable_groot2 = LaunchConfiguration('enable_groot2')
    enable_sqlite_log = LaunchConfiguration('enable_sqlite_log')
    sqlite_log_dir = LaunchConfiguration('sqlite_log_dir')
    sqlite_log_tag = LaunchConfiguration('sqlite_log_tag')
    enable_bt_monitor = LaunchConfiguration('enable_bt_monitor')
    bt_monitor_port = LaunchConfiguration('bt_monitor_port')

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

    led_node = Node(
        package='social_interfaces',
        executable='led_interface_node',
        name='led_interface_node',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'catalog_file': default_led_catalog,
                'passive_mode': led_passive_mode,
                'enable_rviz_markers': enable_led_rviz_markers,
                'use_legacy_firmware_fallback': use_legacy_led_fallback,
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
                'enable_sqlite_log': enable_sqlite_log,
                'sqlite_log_dir': sqlite_log_dir,
                'sqlite_log_tag': sqlite_log_tag,
            },
        ],
    )

    bt_monitor_node = Node(
        package='social_interfaces',
        executable='bt_monitor_web.py',
        name='bt_monitor_web',
        output='screen',
        condition=IfCondition(enable_bt_monitor),
        arguments=[
            '--mode', 'auto',
            '--port', bt_monitor_port,
            '--log-dir', sqlite_log_dir,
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
        DeclareLaunchArgument('led_passive_mode', default_value='standard',
                              description='LED P3 passive mode (standard|predictive)'),
        DeclareLaunchArgument('enable_led_rviz_markers', default_value='true',
                              description='Publish 90-LED MarkerArray for RViz visualization'),
        DeclareLaunchArgument('use_legacy_led_fallback', default_value='false',
                              description='Map social LED IDs 20..32 to legacy 10..19 IDs'),
        DeclareLaunchArgument('enable_groot2', default_value='false',
                              description='Enable Groot2 live BT monitor publisher'),
        DeclareLaunchArgument('enable_sqlite_log', default_value='true',
                              description='Record enriched BT SQLite .db3 log'),
        DeclareLaunchArgument('sqlite_log_dir', default_value='~/.ros/social_interfaces/logs',
                              description='Directory where SIM writes .db3 session logs'),
        DeclareLaunchArgument('sqlite_log_tag', default_value='',
                              description='Optional tag appended to .db3 session filename'),
        DeclareLaunchArgument('enable_bt_monitor', default_value='false',
                              description='Launch local FastAPI BT live/replay web monitor'),
        DeclareLaunchArgument('bt_monitor_port', default_value='8090',
                              description='HTTP/WebSocket port for BT web monitor'),
        audio_node,
        led_node,
        sim_node,
        bt_monitor_node,
    ])
