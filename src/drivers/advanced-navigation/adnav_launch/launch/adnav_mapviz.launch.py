"""Advanced Navigation driver + Mapviz.

Starts the serial driver (optional), sets the local origin from the first valid
GNSS fix and shows /adnav_node/nav_sat_fix on a satellite map in Mapviz.

  ros2 launch adnav_launch adnav_mapviz.launch.py
  ros2 launch adnav_launch adnav_mapviz.launch.py start_driver:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _mapviz_env():
    """Environment for mapviz limited to ROS libraries.

    Mapviz (from /opt/ros) is built against the system Qt and libraries.
    Custom builds in LD_LIBRARY_PATH (e.g. a Qt without OpenSSL, older gdal or
    proj) get loaded instead, which breaks HTTPS tile requests
    ('Protocol "https" is unknown') or crashes with 'realloc(): invalid
    pointer'. Keep only LD_LIBRARY_PATH entries inside the ament/colcon
    prefixes and drop Qt plugin overrides.
    """
    prefixes = [
        os.path.realpath(p)
        for p in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if p
    ]

    def in_ros_prefix(path):
        path = os.path.realpath(path)
        return any(path == pre or path.startswith(pre + os.sep) for pre in prefixes)

    ld_paths = [
        p for p in os.environ.get('LD_LIBRARY_PATH', '').split(os.pathsep)
        if p and in_ros_prefix(p)
    ]
    return {
        'LD_LIBRARY_PATH': os.pathsep.join(ld_paths),
        'QT_PLUGIN_PATH': '',
        'QT_QPA_PLATFORM_PLUGIN_PATH': '',
        'QML_IMPORT_PATH': '',
        'QML2_IMPORT_PATH': '',
    }


def generate_launch_description():
    pkg_dir = get_package_share_directory('adnav_launch')

    start_driver = LaunchConfiguration('start_driver')
    mapviz_config = LaunchConfiguration('mapviz_config')
    fix_topic = LaunchConfiguration('fix_topic')

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_driver', default_value='true',
            description='Also start the Advanced Navigation serial driver.'),
        DeclareLaunchArgument(
            'mapviz_config',
            default_value=os.path.join(pkg_dir, 'config', 'adnav_mapviz.mvc'),
            description='Mapviz configuration file.'),
        DeclareLaunchArgument(
            'fix_topic', default_value='/adnav_node/nav_sat_fix',
            description='NavSatFix topic used to set the local origin.'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_dir, 'launch', 'adnav_serial.launch.py')),
            condition=IfCondition(start_driver),
        ),

        Node(
            package='mapviz',
            executable='mapviz',
            name='mapviz',
            parameters=[{'config': mapviz_config}],
            additional_env=_mapviz_env(),
        ),

        # Sets the wgs84 -> map origin from the first fix that is not STATUS_NO_FIX.
        Node(
            package='swri_transform_util',
            executable='initialize_origin.py',
            name='initialize_origin',
            parameters=[{'local_xy_frame': 'map'}],
            remappings=[('fix', fix_topic)],
        ),

        # Fix + IMU orientation -> Odometry arrow and heading text for Mapviz.
        Node(
            package='adnav_launch',
            executable='adnav_heading_viz.py',
            name='adnav_heading_viz',
            parameters=[{'local_xy_frame': 'map'}],
            remappings=[
                ('fix', fix_topic),
                ('imu', '/adnav_node/imu'),
                ('twist', '/adnav_node/twist'),
                ('filter_status', '/adnav_node/filter_status'),
                ('odom', '/adnav_node/heading_odom'),
                ('heading_text', '/adnav_node/heading_text'),
            ],
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='swri_transform',
            arguments=['--frame-id', 'map', '--child-frame-id', 'origin'],
        ),
    ])
