"""Real vehicle: frames + sensor drivers + autonomy stack (+ operator UI).

Same autonomy launch and same parameter files as the simulation; only the data
source (real drivers instead of Gazebo) and use_sim_time differ.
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
    description_dir = get_package_share_directory('cobra91a18_rc_description')

    def include(path, arguments=None, condition=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments=(arguments or {}).items(),
            condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('sensors', default_value='true', description='Start the sensor drivers.'),
        DeclareLaunchArgument('ui', default_value='true', description='Start RViz, Mapviz and the waypoint follower.'),
        DeclareLaunchArgument('use_kiss_icp', default_value='false'),

        include(os.path.join(description_dir, 'launch', 'description.launch.py'), 
                {'use_sim_time': 'false'}),
        
        include(os.path.join(this_dir, 'launch', 'sensors.launch.py'), 
                condition=IfCondition(LaunchConfiguration('sensors'))),
        
        include(os.path.join(this_dir, 'launch', 'autonomy.launch.py'),
                {'use_sim_time': 'false',
                 'use_kiss_icp': LaunchConfiguration('use_kiss_icp')}),
        
        include(os.path.join(this_dir, 'launch', 'visualization.launch.py'),
                {'use_sim_time': 'false'},
                condition=IfCondition(LaunchConfiguration('ui'))),
    ])
