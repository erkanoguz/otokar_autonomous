"""Spawn the cobra91A18_rc into a running Gazebo world and start its interfaces."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('cobra91a18_rc_sim')
    defaults = {'world': 'sonoma_raceway', 'x': '0.0', 'y': '0.0', 'z': '0.57', 'yaw': '0.0'}
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    spawn = Node(package='ros_gz_sim', executable='create', output='screen', arguments=[
        '-world', LaunchConfiguration('world'), '-name', 'cobra91a18_rc',
        '-file', os.path.join(share, 'models', 'cobra91a18_rc', 'model.sdf'),
        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
        '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')])
    interfaces = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(share, 'launch', 'interfaces.launch.py')))
    return LaunchDescription(args + [spawn, interfaces])
