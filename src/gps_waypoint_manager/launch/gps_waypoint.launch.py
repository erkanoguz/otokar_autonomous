from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package='gps_waypoint_manager',
            executable='interactive_waypoint_follower',
            output='screen',
            parameters=[
                {'use_sim_time': True}
            ],
        ),

    ])