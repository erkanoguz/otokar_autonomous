"""Real sensors of the cobra91A18_rc, remapped to the topics the autonomy stack expects.

  LSLiDAR CH128X1            -> /lidar/points  (frame lidar_link)
  Advanced Navigation INS    -> /imu/data, /gps/fix, /ins/odometry

NOT TESTED ON THE VEHICLE YET. Check before the first run:
  * config/sensors/lslidar_ch128x1.yaml : device_ip, msop_port, difop_port
  * config/sensors/adnav_serial.yaml    : com_port, baud_rate
  * /ins/odometry needs the odometry publisher of adnav_driver (branch
    advanced-naviation-odometry-message). Without it the EKFs have no velocity
    input and odom -> base_link is not published.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    sensors_dir = os.path.join(
        get_package_share_directory('cobra91a18_rc_bringup'), 'config', 'sensors')

    # Namespace "lidar" + topic "points" = /lidar/points. The namespace must
    # match the top-level key of the yaml file.
    lidar = LifecycleNode(
        package='lslidar_driver',
        executable='lslidar_driver_node',
        name='lslidar_driver_node',
        namespace='lidar',
        parameters=[os.path.join(sensors_dir, 'lslidar_ch128x1.yaml')],
        output='screen',
    )

    ins = Node(
        package='adnav_driver',
        executable='adnav_driver',
        name='adnav_node',
        parameters=[os.path.join(sensors_dir, 'adnav_serial.yaml')],
        remappings=[
            ('adnav_node/imu', '/imu/data'),
            ('adnav_node/nav_sat_fix', '/gps/fix'),
            ('adnav_node/odometry', '/ins/odometry'),
        ],
        emulate_tty=True,
        output='screen',
    )

    return LaunchDescription([lidar, ins])
