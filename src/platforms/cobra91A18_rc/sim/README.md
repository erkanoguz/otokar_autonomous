# cobra91A18_rc simulation prototype (ROS 2 Jazzy / Gazebo Harmonic)

Extract the cobra91a18_rc_sim directory into ~/otokar_ws/src.

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-tf2-ros ros-jazzy-rviz2
source /opt/ros/jazzy/setup.bash
cd ~/otokar_ws
colcon build --symlink-install --packages-select cobra91a18_rc_sim
source install/setup.bash
ros2 launch cobra91a18_rc_sim simulation.launch.py
```

In a second sourced terminal:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 2.0}, angular: {z: 0.2}}'
```

Stop the publisher with Ctrl+C then explicitly send zero:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

Check `ros2 topic list`, `gz topic -l`, `ros2 topic hz /lidar/points`, `ros2 topic echo /gps/fix --once`, `ros2 topic echo /imu/data --once`, `ros2 topic echo /wheel/odometry --once`. RViz: set Fixed Frame to odom (or lidar_link for initial sensor checks), add PointCloud2 /lidar/points, Best Effort reliability.

Gazebo LiDAR base topic lidar/points produces a LaserScan topic plus a PointCloudPacked topic with /points suffix. If the cloud is absent, check `gz topic -l` and adjust config/bridge.yaml to the actual cloud topic. Sensor frame names are requested via gz_frame_id; inspect headers and match static TF names if your installed Gazebo version differs.

Standalone Gazebo: from package source directory, `export GZ_SIM_RESOURCE_PATH="$PWD/models:$GZ_SIM_RESOURCE_PATH"; gz sim -r worlds/test.sdf`.

Prototype only: rigid body, four driven wheels, front steering; no suspension, drivetrain or real tire calibration. Body and mass properties are approximations, not OEM data. GPS reference is arbitrary (41 N, 29 E), IMU/GPS idealized. No Nav2 or EKF yet. Wheel odometry TF is bridged for standalone testing; disable that TF bridge when an EKF publishes odom -> base_link. No robot_state_publisher or wheel TF in this initial version. LiDAR angular grid approximates sensor, not exact physical scan pattern. Gazebo runtime was not available in the creation environment; XML and Python syntax checked only.
