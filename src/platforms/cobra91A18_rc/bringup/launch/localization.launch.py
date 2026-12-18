"""Dual EKF + navsat_transform (robot_localization).

  ekf_filter_node_odom : odom -> base_link   (odometry/local)
  ekf_filter_node_map  : map  -> odom        (odometry/global)
  navsat_transform     : gps/fix -> odometry/gps
"""
import launch.actions
import launch_ros.actions
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rl_params_file = LaunchConfiguration("params_file")
    use_sim_time = ParameterValue(
        LaunchConfiguration("use_sim_time"), value_type=bool)

    # Velocity source for both EKFs (odom0):
    #   ins   -> /ins/odometry  GNSS/INS body velocity (no wheel odometry needed)
    #   wheel -> /odom          wheel odometry
    odom_topic = PythonExpression([
        "'ins/odometry' if '", LaunchConfiguration("odom_source"),
        "' == 'ins' else 'odom'"])

    return LaunchDescription(
        [
            launch.actions.DeclareLaunchArgument(
                "params_file",
                description="robot_localization parameter file of the platform.",
            ),
            launch.actions.DeclareLaunchArgument(
                "use_sim_time", default_value="false"
            ),
            launch.actions.DeclareLaunchArgument(
                "odom_source", default_value="ins",
                choices=["ins", "wheel"],
                description="Velocity source for the EKFs: ins (GNSS/INS) or wheel.",
            ),
            launch_ros.actions.Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node_odom",
                output="screen",
                parameters=[rl_params_file, {"use_sim_time": use_sim_time, "odom0": odom_topic}],
                remappings=[("odometry/filtered", "odometry/local")],
            ),
            launch_ros.actions.Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node_map",
                output="screen",
                parameters=[rl_params_file, {"use_sim_time": use_sim_time, "odom0": odom_topic}],
                remappings=[("odometry/filtered", "odometry/global")],
            ),
            launch_ros.actions.Node(
                package="robot_localization",
                executable="navsat_transform_node",
                name="navsat_transform",
                output="screen",
                parameters=[rl_params_file, {"use_sim_time": use_sim_time}],
                remappings=[
                    ("odometry/filtered", "odometry/global"),
                ],
            ),
        ]
    )
