"""Standalone test: the vehicle in the small test world, without the autonomy stack."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    share = get_package_share_directory('cobra91a18_rc_sim')
    resource = (os.path.join(share, 'models') + os.pathsep
                + os.environ.get('GZ_SIM_RESOURCE_PATH', ''))

    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource),
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', os.path.join(share, 'worlds', 'test.sdf')],
            output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'interfaces.launch.py'))),
    ])
