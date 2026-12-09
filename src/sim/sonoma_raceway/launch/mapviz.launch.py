import launch
import launch.actions
import launch.substitutions
import launch_ros.actions
import os
from ament_index_python.packages import get_package_share_directory

gps_wpf_dir = get_package_share_directory("sonoma_raceway")
mapviz_config_file = os.path.join(gps_wpf_dir, "config", "gps_wpf_demo.mvc")


def generate_launch_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package="mapviz",
            executable="mapviz",
            name="mapviz",
            parameters=[{"config": mapviz_config_file}]
        ),
        launch_ros.actions.Node(
            package="swri_transform_util",
            executable="initialize_origin.py",
            name="initialize_origin",
            # parameters=[
            #     {'local_xy_frame': 'map'},
            #     {'local_xy_origin': 'test_area'},
            #     {'local_xy_origins': """[
            #         {
            #             "name": "test_area",
            #             "latitude": 40.72319209387139,
            #             "longitude": 30.370592530706368,
            #             "altitude": 0.0,
            #             "heading": 0.0
            #         }
            #     ]"""}

            # ],

            remappings=[
                ("fix", "gps/fix"),
            ],
        ),
        launch_ros.actions.Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="swri_transform",
            arguments=["0", "0", "0", "0", "0", "0", "map", "origin"]
        )
    ])
