

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

PKG = get_package_share_directory('sim')
WORLD_NAME = "ch128x1_ackermann_baylands_world"

def generate_launch_description():
    """Generate Gazebo simulation with robot and terrain."""
        
    world_sdf_path = os.path.join(PKG, 'model', WORLD_NAME + '.sdf')
    bridge_cfg = os.path.join(PKG, 'config', 'bridge.yaml')
    nav2_bringup_dir = FindPackageShare("nav2_bringup")
    ground_seg_dir = FindPackageShare("ground_segmentation_ros2")
    kiss_icp_dir = FindPackageShare("kiss_icp")


    # Construct Gazebo launch arguments
    ign_args = '-v4 -r ' + world_sdf_path
    
    # Launch Gazebo
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': ign_args
        }.items()
    )
    
    # ROS 2 <-> Gazebo bridge    
    ign_ros2_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg}],
        output='screen'
    )
    
    # Static transform: base_link -> front_laser
    # We don't use tf from Gazebo because it interferes with kiss_icp's odometry frame associations. 
    # Instead, we publish a static transform with the same parameters as the one in Gazebo.
    static_tf_front_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0.5', '0', '0.115', '0', '0', '0', 'base_link', 'lidar_link'],
        parameters=[{'use_sim_time': True}],
    )


    # KISS-ICP odometry
    kiss_icp_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [kiss_icp_dir, "/launch/odometry.launch.py"]
        ),
        launch_arguments={
            "topic": "/lidar/points",
            "base_frame": "base_link",
            "lidar_odom_frame": "odom",
            "invert_odom_tf": "False", 
            "visualize": "False",
            "config_file": PathJoinSubstitution(
                [PKG, "config/kiss_icp_config.yaml"]
            ),
            "use_sim_time": "True",
        }.items()
    )
    

    # Ground segmentation
    ground_seg_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [ground_seg_dir, "/launch/ground_segmentation.launch.py"]
        ),
        launch_arguments={
            "pointcloud_topic": "/lidar/points",
            "params_file": PathJoinSubstitution(
                [PKG, "config/gseg3d_config.yaml"]
            ),
            "use_sim_time": "True",
        }.items()
    )


    # Nav2 bringup
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([nav2_bringup_dir, "launch", "bringup_launch.py"])
        ),
        launch_arguments={
            "use_sim_time": "True",
            "slam": "False",
            "use_localization": "False",
            "autostart": "True",
            "use_composition": "False",
            "use_respawn": "False",
            "params_file": PathJoinSubstitution([PKG, "config", "nav2_config.yaml"]),
        }.items(),
    )


    # Static map -> odom transform
    # We don't use a mapper in the demo so provide a static transform between map and odom.
    map_to_odom_tf = Node(
        package="tf2_ros",
        output="screen",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        parameters=[{"use_sim_time": True}],
    )

    # RViz2 visualization
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([nav2_bringup_dir, "launch", "rviz_launch.py"])
        ),
        launch_arguments={
            "use_sim_time": "True",
        }.items()
    )
    

    return LaunchDescription([gazebo_launch, ign_ros2_bridge, static_tf_front_laser, kiss_icp_launch, ground_seg_launch, nav2_bringup, map_to_odom_tf, rviz_launch])

