"""Sonoma Raceway simulation: Gazebo world + a platform and its autonomy stack.

The platform is selected with platform:=<name>. It has to provide
  <name>_sim      launch/spawn.launch.py          args: world, x, y, z, yaw
  <name>_bringup  launch/autonomy.launch.py       args: use_sim_time
                  launch/visualization.launch.py  args: use_sim_time, rviz, mapviz
"""
import os
import subprocess
import tempfile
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
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context):
    platform = LaunchConfiguration("platform").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"

    platform_sim_dir = get_package_share_directory(platform + "_sim")
    platform_bringup_dir = get_package_share_directory(platform + "_bringup")
    sim_dir = get_package_share_directory("sonoma_raceway")
    ros_gz_dir = get_package_share_directory("ros_gz_sim")

    # Sonoma Raceway world
    world_xacro = os.path.join(sim_dir, "worlds", "sonoma_raceway.sdf.xacro")

    # Generate a temporary world SDF from the xacro
    fd, world_sdf = tempfile.mkstemp(prefix="sonoma_raceway_", suffix=".sdf")
    os.close(fd)
    subprocess.run(
        ["xacro", "-o", world_sdf,
         "headless:=" + ("false" if gui else "true"), world_xacro],
        check=True,
    )

    # Read actual world name
    world_name = ET.parse(world_sdf).getroot().find("world").attrib["name"]
    print(f"Gazebo world name: {world_name}")

    # Remove temporary file on shutdown
    def cleanup(context):
        if os.path.exists(world_sdf):
            os.remove(world_sdf)
        return []

    remove_temp_sdf_file = RegisterEventHandler(
        OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])
    )

    # Gazebo server
    gazebo_server = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-s", world_sdf],
        output="screen",
    )

    # Gazebo GUI
    gazebo_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_dir, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": "-v4 -g"}.items(),
        condition=IfCondition(LaunchConfiguration("gui")),
    )

    # Spawn the platform, bridge its topics, publish its frames
    spawn_platform = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(platform_sim_dir, "launch", "spawn.launch.py")),
        launch_arguments={
            "world": world_name,
            "x": LaunchConfiguration("x_pose"),
            "y": LaunchConfiguration("y_pose"),
            "z": LaunchConfiguration("z_pose"),
            "yaw": LaunchConfiguration("yaw"),
        }.items(),
    )

    # The platform's own autonomy stack (the same launch file runs on the real vehicle)
    autonomy = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(platform_bringup_dir, "launch", "autonomy.launch.py")),
        launch_arguments={
            "use_sim_time": "true",
        }.items(),
    )

    # RViz, Mapviz, click-to-drive waypoints
    visualization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(platform_bringup_dir, "launch", "visualization.launch.py")),
        launch_arguments={
            "use_sim_time": "true",
            "rviz": LaunchConfiguration("rviz"),
            "mapviz": LaunchConfiguration("mapviz"),
        }.items(),
    )

    return [
        remove_temp_sdf_file,
        gazebo_server,
        gazebo_client,
        spawn_platform,
        autonomy,
        visualization,
    ]


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            "platform", default_value="cobra91a18_rc",
            description="Platform name: uses <platform>_sim and <platform>_bringup."),
        DeclareLaunchArgument("x_pose", default_value="0"),
        DeclareLaunchArgument("y_pose", default_value="0"),
        DeclareLaunchArgument("z_pose", default_value="1"),
        DeclareLaunchArgument("yaw", default_value="0"),
        DeclareLaunchArgument(
            "gui", default_value="true", description="Start the Gazebo GUI."),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("mapviz", default_value="true"),
        OpaqueFunction(function=launch_setup),
    ])
