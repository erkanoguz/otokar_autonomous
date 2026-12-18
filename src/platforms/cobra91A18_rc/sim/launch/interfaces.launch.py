"""ROS <-> Gazebo bridge and sensor frames for the simulated cobra91A18_rc."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('cobra91a18_rc_sim')
    description_dir = get_package_share_directory('cobra91a18_rc_description')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(share, 'config', 'bridge.yaml'),
            'use_sim_time': True,
        }],
        output='screen',
    )

    # base_link -> lidar_link / gps_link / imu_link come from the URDF, the
    # same one the real vehicle uses.
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_dir, 'launch', 'description.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    return LaunchDescription([bridge, description])
