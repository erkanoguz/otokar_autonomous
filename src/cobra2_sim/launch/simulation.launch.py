import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    share = get_package_share_directory('cobra2_sim')
    resource = os.path.join(share, 'models') + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    actions = [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource),
        ExecuteProcess(cmd=['gz', 'sim', '-r', os.path.join(share, 'worlds', 'test.sdf')], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'), 'use_sim_time': True}], output='screen')]
    for child, xyz in {'lidar_link': ['3.85', '0', '1.84'], 'gps_link': ['0.5', '0', '1.82'], 'imu_link': ['1.8', '0', '0.65']}.items():
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher', name='tf_'+child, arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2], '--frame-id', 'base_link', '--child-frame-id', child], parameters=[{'use_sim_time': True}]))
    return LaunchDescription(actions)
