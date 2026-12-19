# MineGuard C1

**English** · [简体中文](README.zh-CN.md)

**ROS Melodic · Gazebo Classic 9 · Ubuntu 18.04 · [BSD-3-Clause](LICENSE)**

Bring a four-wheel robot into your own Gazebo world. Test a mapping pipeline with synchronized simulation time, wheel odometry and sensor streams before you connect a navigation stack.

## Build in a fresh catkin workspace

Install ROS, Gazebo and rosdep for the target environment first.

```bash
source /opt/ros/melodic/setup.bash
mkdir -p ~/mineguard_ws/src
git clone https://github.com/junanxx9527-rgb/MineGuard.git ~/mineguard_ws/src/mineguard_robot
cd ~/mineguard_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

## Spawn the robot

Choose one command. The first starts an empty world. The second expects your own world file.

```bash
roslaunch mineguard_robot sim.launch
roslaunch mineguard_robot sim.launch world:=/absolute/path/to/your.world x:=1.0 y:=0.5 yaw:=0.0
```

For a running Gazebo instance, start Gazebo with the workspace sourced and `gazebo_ros_api_plugin` loaded. In a second sourced terminal run

```bash
roslaunch mineguard_robot spawn.launch x:=1.0 y:=0.5 z:=0.03 yaw:=0.0
```

Use metres and radians. Choose a clear spawn point. Fixed topic and TF names support one C1 per ROS master by default. The drive accepts `turn_scale` from 1.0 to 2.5 and defaults to 2.0.

## Check movement and sensor output

In a clear simulation area, source the workspace in another terminal and send a slow forward command.

```bash
rostopic pub -r 10 /mineguard/cmd_vel geometry_msgs/Twist '{linear: {x: 0.10}, angular: {z: 0.0}}'
```

Stop publishing with Ctrl+C. After roughly 0.4 seconds of simulation time without commands, the drive sets the speed target to zero.

| Under `/mineguard/` | Signal |
| --- | --- |
| `cmd_vel` | Forward and yaw commands |
| `wheel_odom` and `joint_states` | Integrated odometry and wheel joints |
| `lidar/points` | 3D points with ring and time |
| `imu/data` | Inertial readings |
| `front/image_raw` and `front/depth/image_raw` | Color and depth images |

The original project validation covered both launch paths in a simple test world, motion, stopping, TF and sensor output. RGB-D needs rendering support. Supply your own world, SLAM, navigation and obstacle avoidance. This package is for simulation. No field safety claims are made.

[Integration notes](docs/architecture.md) · [Launch files](launch) · [Robot description](urdf)
