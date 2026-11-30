import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    share = get_package_share_directory('cobra2_sim')
    defaults = {'world': 'sonoma_raceway', 'x': '0.0', 'y': '0.0', 'z': '0.57', 'yaw': '0.0'}
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    spawn = Node(package='ros_gz_sim', executable='create', output='screen', arguments=[
        '-world', LaunchConfiguration('world'), '-name', 'cobra2',
        '-file', os.path.join(share, 'models', 'cobra2', 'model.sdf'),
        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
        '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')])
    bridge = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'interfaces.launch.py')))
    return LaunchDescription(args + [spawn, bridge])
