# Platforms

One folder per vehicle. Everything that is specific to a vehicle lives here,
including its autonomy launch files and parameters, so each platform can use a
different stack.

    <name>/
    ├── description/   package <name>_description : URDF with base_link -> sensor frames
    ├── bringup/       package <name>_bringup     : autonomy launch + config, real-vehicle launch
    └── sim/           package <name>_sim         : Gazebo model, bridge, spawn

Folder names can repeat between platforms; package names must stay unique, so
keep the `<name>_` prefix in `package.xml` and `CMakeLists.txt`.

## What the simulation worlds expect

`ros2 launch sonoma_raceway gazebo_gps_world.launch.py platform:=<name>` uses

| Package | Launch file | Arguments |
|---|---|---|
| `<name>_sim` | `spawn.launch.py` | `world`, `x`, `y`, `z`, `yaw` |
| `<name>_bringup` | `autonomy.launch.py` | `use_sim_time` |
| `<name>_bringup` | `visualization.launch.py` | `use_sim_time`, `rviz`, `mapviz` |

## Simulation and real vehicle share one autonomy launch

`autonomy.launch.py` does not know where its data comes from. Gazebo (through
the bridge in `<name>_sim`) and the real drivers (`sensors.launch.py`) publish
the same topics and frames, e.g. for cobra91A18_rc:

| Topic | Type |
|---|---|
| `/lidar/points` | `sensor_msgs/PointCloud2` |
| `/imu/data` | `sensor_msgs/Imu` |
| `/gps/fix` | `sensor_msgs/NavSatFix` |
| `/ins/odometry` (or `/odom` with `odom_source:=wheel`) | `nav_msgs/Odometry` |

Frames: `base_link`, `lidar_link`, `imu_link`, `gps_link`. The vehicle is driven
with `geometry_msgs/Twist` on `/cmd_vel`.
