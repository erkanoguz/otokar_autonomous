
import os
import tempfile
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)

from launch.substitutions import PathJoinSubstitution
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition


def launch_setup(context):

    cobra2_dir = get_package_share_directory("cobra2_sim")
    gps_wp_manager_dir = get_package_share_directory("gps_waypoint_manager")
    sim_dir = get_package_share_directory("sonoma_raceway")
    ground_seg_dir = get_package_share_directory("ground_segmentation_ros2")
    ros_gz_dir = get_package_share_directory("ros_gz_sim")
    bringup_dir = get_package_share_directory('nav2_bringup')
    kiss_icp_dir = get_package_share_directory("kiss_icp")

    # Sonoma Raceway world
    world_xacro = os.path.join(
        sim_dir,
        "worlds",
        "sonoma_raceway.sdf.xacro"
    )

    # Create temporary SDF file
    fd, world_sdf = tempfile.mkstemp(
        prefix="cobra2_sonoma_",
        suffix=".sdf"
    )
    os.close(fd)

    # Generate world SDF from xacro
    subprocess.run(
        [
            "xacro",
            "-o", world_sdf,
            "headless:=false",
            world_xacro
        ],
        check=True
    )

    # Decalre the launch arguments
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="True",
        description="Use simulation (Gazebo) clock if true",
    )

    # Read actual world name
    root = ET.parse(world_sdf).getroot()
    world_element = root.find("world")
    world_name = world_element.attrib["name"]

    print(f"Gazebo world name: {world_name}")

    # Remove temporary file on shutdown
    def cleanup(context):
        if os.path.exists(world_sdf):
            os.remove(world_sdf)
        return []

    remove_temp_sdf_file = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[
                OpaqueFunction(function=cleanup)
            ]
        )
    )

    # Gazebo server
    gazebo_server = ExecuteProcess(
        cmd=[
            "gz", "sim",
            "-r",
            "-s",
            world_sdf
        ],
        output="screen"
    )

    # Gazebo GUI
    gazebo_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_dir,
                "launch",
                "gz_sim.launch.py"
            )
        ),
        launch_arguments={
            "gz_args": "-v4 -g"
        }.items()
    )

    # Spawn COBRA II
    gz_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                cobra2_dir,
                "launch",
                "spawn.launch.py"
            )
        ),
        launch_arguments={
            "world": world_name,
            "x": LaunchConfiguration("x_pose"),
            "y": LaunchConfiguration("y_pose"),
            "z": LaunchConfiguration("z_pose"),
            "yaw": LaunchConfiguration("yaw"),
        }.items()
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
            "invert_odom_tf": "true", 
            "publish_odom_tf": "false",
            "visualize": "True",
            "config_file": PathJoinSubstitution(
                [sim_dir, "config/kiss_icp_config.yaml"]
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
            "params_file":  PathJoinSubstitution(
                [sim_dir, "config/gsec3d_param.yaml"]
            ), 
            "use_sim_time": "True",
        }.items()
    )

    navigation2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": "True",
            "params_file": os.path.join(sim_dir, "config", "nav2_no_map_params.yaml"),
            "autostart": "True",
        }.items(),
    )

    robot_localization_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, 'launch/dual_ekf_navsat.launch.py'))
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", 'rviz_launch.py')),
        condition=IfCondition('True')
    )

    mapviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, "launch", 'mapviz.launch.py')),
        condition=IfCondition('True')
    )


    interactive_wp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gps_wp_manager_dir, "launch", 'gps_waypoint.launch.py')),
        condition=IfCondition('True')
    )


    return [
        remove_temp_sdf_file,
        gazebo_server,
        gazebo_client,
        gz_robot,
        navigation2_cmd,
        robot_localization_cmd,
        ground_seg_launch,
        rviz_cmd,
        mapviz_cmd,
        interactive_wp
    ]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "x_pose",
            default_value="0"
        ),

        DeclareLaunchArgument(
            "y_pose",
            default_value="0"
        ),

        DeclareLaunchArgument(
            "z_pose",
            default_value="1"
        ),

        DeclareLaunchArgument(
            "yaw",
            default_value="0"
        ),

        OpaqueFunction(function=launch_setup),

    ])
