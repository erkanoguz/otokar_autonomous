"""Operator UI: RViz, Mapviz and the click-to-drive GPS waypoint follower."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    this_dir = get_package_share_directory('cobra91a18_rc_bringup')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    gps_wp_manager_dir = get_package_share_directory('gps_waypoint_manager')

    use_sim_time = LaunchConfiguration('use_sim_time')

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'rviz_launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    mapviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(this_dir, 'launch', 'mapviz.launch.py')),
        condition=IfCondition(LaunchConfiguration('mapviz')),
    )

    # Follows the points clicked in Mapviz, so it only makes sense with Mapviz.
    interactive_waypoints = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gps_wp_manager_dir, 'launch', 'gps_waypoint.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(LaunchConfiguration('mapviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('mapviz', default_value='true'),
        rviz,
        mapviz,
        interactive_waypoints,
    ])
