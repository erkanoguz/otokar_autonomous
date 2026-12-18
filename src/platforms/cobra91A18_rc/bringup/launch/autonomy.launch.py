"""Autonomy stack of the cobra91A18_rc: localization, perception, navigation.

Used unchanged by the simulation (use_sim_time:=true) and by the real vehicle
(bringup.launch.py). It does not care where the data comes from; it expects
/lidar/points, /imu/data, /gps/fix and /ins/odometry (or /odom) plus the
base_link -> sensor frames. Parameters are in the config/ directory of this
package.
"""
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
    ground_seg_dir = get_package_share_directory('ground_segmentation_ros2')
    kiss_icp_dir = get_package_share_directory('kiss_icp')

    use_sim_time = LaunchConfiguration('use_sim_time')
    pointcloud_topic = LaunchConfiguration('pointcloud_topic')

    def config(name):
        return os.path.join(this_dir, 'config', name)

    # Dual EKF + navsat_transform: odom -> base_link and map -> odom
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(this_dir, 'launch', 'localization.launch.py')),
        launch_arguments={
            'params_file': config('ekf_navsat_params.yaml'),
            'use_sim_time': use_sim_time,
            'odom_source': LaunchConfiguration('odom_source'),
        }.items(),
    )

    # KISS-ICP lidar odometry (optional, publishes no TF: the EKF owns odom -> base_link)
    kiss_icp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(kiss_icp_dir, 'launch', 'odometry.launch.py')),
        launch_arguments={
            'topic': pointcloud_topic,
            'base_frame': 'base_link',
            'lidar_odom_frame': 'odom',
            'invert_odom_tf': 'true',
            'publish_odom_tf': 'false',
            'visualize': 'false',
            'config_file': config('kiss_icp_params.yaml'),
            'use_sim_time': use_sim_time,
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_kiss_icp')),
    )

    # Ground segmentation: feeds the ground consistency costmap layer
    ground_segmentation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ground_seg_dir, 'launch', 'ground_segmentation.launch.py')),
        launch_arguments={
            'pointcloud_topic': pointcloud_topic,
            'params_file': config('ground_segmentation_params.yaml'),
            'use_sim_time': use_sim_time,
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': config('nav2_params.yaml'),
            'autostart': 'True',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='true for Gazebo or bag playback, false on the vehicle.'),
        DeclareLaunchArgument(
            'odom_source', default_value='ins', choices=['ins', 'wheel'],
            description='Velocity source for the EKFs: ins (/ins/odometry) or wheel (/odom).'),
        DeclareLaunchArgument(
            'pointcloud_topic', default_value='/lidar/points'),
        DeclareLaunchArgument(
            'use_kiss_icp', default_value='false',
            description='Also run KISS-ICP lidar odometry.'),
        localization,
        kiss_icp,
        ground_segmentation,
        navigation,
    ])
