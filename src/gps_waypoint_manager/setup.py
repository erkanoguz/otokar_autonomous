import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'gps_waypoint_manager'

setup(
    name=package_name,
    version='0.0.1',

    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='developer',
    maintainer_email='developer@example.com',

    description='Mapviz GPS waypoint manager for Nav2',
    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'interactive_waypoint_follower = '
            'gps_waypoint_manager.interactive_waypoint_follower:main',

            'gps_waypoint_logger = gps_waypoint_manager.gps_waypoint_logger:main',
            'logged_waypoint_follower = gps_waypoint_manager.logged_waypoint_follower:main',
        ],

    },
)