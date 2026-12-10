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
        ),

        # Sets the wgs84 -> map origin from the first fix that is not STATUS_NO_FIX.
        Node(
            package='swri_transform_util',
            executable='initialize_origin.py',
            name='initialize_origin',
            parameters=[{'local_xy_frame': 'map'}],
            remappings=[('fix', fix_topic)],
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='swri_transform',
            arguments=['--frame-id', 'map', '--child-frame-id', 'origin'],
        ),
    ])
