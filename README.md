# Pluto
__Central repository for our second quadruped robodog "Pluto"__

## READ MORE ON THE [WIKI](https://github.com/wggRobotic/Team-Docs/wiki/Pluto-%E2%80%93-Rescue-Quadruped)

This repo contains all the software of pluto's walking system as well as a simulation in mujoco. Commands and debugging data are sent and available through ros2 topics.

<img width="48%" src="media/rviz.png" /> <img width="48%" src="media/mujoco.png" />

# Table of Contents

## Table of Contents

- [Usage](#usage)
- [Setup](#setup)
    - [Docker](#docker)
    - [Native](#native)
        - [Dependencies](#dependencies)
        - [Debugging](#debugging)
- [Repository Structure](#repository-structure)
- [Robot model frame tree](#robot-model-frame-tree)
- [Software Architecture](#software-architecture)
    - [Dynamic Walk System (MPC-based)](#dynamic-walk-system-mpc-based)
    - [Dependency Tree](#dependency-tree)
- [ROS2 Integration](#ros2-integration)
    - [Packages](#packages)
        - [pluto_rviz_plugins](#pluto_rviz_plugins)
        - [pluto_controllers](#pluto_controllers)
    - [Topics](#topics)
        - [Subscriptions](#subscriptions)
        - [Publishers](#publishers)
- [TODO](#todo)

# Usage

__ros2 robot state publisher__
```
python3 launch/rsp.py
```

__MuJoCo Simulation__
```
python3 launch/mujoco.py
```
| Flag | Description | 
|------|-------------|
| `-d`, `-debug` | Launch from debug build |
| `-mpc` | Start mpc/swing control system instead of joint position system |
| `-p`, `-pause` | Start paused |
| `-s factor`, `-slowdown factor` | Run the simulation slowed down by `factor`|

__Gazebo Simulation__
```
python3 launch/gazebo.py
```

# Setup

## Docker
The `docker-compose.yaml` contains the services:
- `rsp` (Robot State Publisher)
- `mujoco` (MuJoCo Simulation)
- `gazebo` (Gazebo Simulation)
- `rviz` (RViz2 visualisation)
- Coming Soon: `robot` (System on real robot)

Build and run with e.g.
```
docker compose build
```
```
docker compose up rsp mujoco
```

Alternatively, if you don't wanna change the launch flags in the compose file run commands, you can also do
```
docker compose run mujoco python3 launch/mujoco.py
```
with the flags you want and start the rsp-service seperately.

Run `. docker_rm.sh` to clean up any orphaned docker containers.

## Native

In the root folder of this repo, run the build script for release build
```
. build.sh
```
or for debug build
```
. build.sh -debug
```

### Dependencies

__MuJoCo Simulation__

Look into the dockerfile for how to install the dependecies

- Eigen3 `sudo apt install -y libeigen3-dev`
- https://github.com/strasdat/Sophus.git
- https://github.com/ros/urdfdom_headers
- https://github.com/ros/urdfdom
- https://github.com/google-deepmind/mujoco
- https://github.com/coin-or/qpOASES.git
- pybind11 `sudo pip3 install "pybind11[global]" --break-system-packages`

Unfortunately, ROS2 ships with an old, incomplete version of the urdfdom headers and libraries, which is why it needs to be installed seperatly. Since they're (most likely, depending on how you installed ros) already installed systemwide, it is recommended to install first `urdfdom_headers` and then `urdfdom` into a custom install destination and not systemwide, such as e.g. `~/home/lib/urdfdom/install`.
Make sure to add the paths to the FRONT of your cmake environment so its discovered before the ros version, in this case
```
export CMAKE_PREFIX_PATH="$HOME/lib/urdfdom_headers/install:$HOME/lib/urdfdom/install:$CMAKE_PREFIX_PATH"
```
If you sourced wrong before building this project for the first time, you may run into include or linking errors. In that case, delete the build directory and start a fresh build.

You also need ros2 installed, this project was developed with jazzy.

Other parts, such as the __pluto_controllers/WalkSystemController__ or the __Gazebo Plugin__ depend on the appropriate ros2 control and gazebo development libraries.

### Debugging
This repo contains a `.vscode/launch.json` with GDB for the VSCode Debugger. 
Start with F5 or in the debug section in the left sidebar.

# Repository Structure
```
pluto/
│
├── .vscode/
│   ├── launch.json/            # gdb debug configurations
│   └── settings.json/          # plugin settings
│
├── config/                 # robot description, simulation files, parameters, rviz2 config etc.
├── media/                  # images, videos, drawio files etc. for the documentation
├── launch/                 # python scripts for launch specific apps
├── ros2_ws/                # ros2_workspace for ros2 controller integration and rviz2 plugin
│
├── src/                    # source code
│   ├── gazebo/                 # Gazebo plugins for the walk system / ros2 controller
│   ├── mujoco/                 # MuJoCo simulation
│   ├── pluto_common/           # common headers for the whole project
│   ├── python/                 # python bindings for mujoco and robot libraries
│   ├── robot/                  # App for on the real robot
│   ├── ros_communicator/       # Communicator implementation with ros2
│   ├── rsp/                    # urdf 1.2 compatible version of the ros2 robot state publisher
│   └── walk_system/            # walk logic for pluto
│
├── build.sh                # build script for the whole project
├── CMakeLists.txt
│
├── docker_rm.sh            # script clean up orphaned docker containers 
├── docker-compose.yaml     # docker compose services
├── dockerfile              # dockerfile for the whole project
│
├── .gitignore
├── LICENSE                 # MIT License
└── README.md               # this file
```

# Robot model frame tree
<div align="center">
<img width="40%" src="media/urdf_tree.drawio.png" />
<div\>

<div align="left"><div\>

# Software Architecture

## Dynamic Walk System (MPC-based)

<img src="media/architecture.drawio.png" />

## Dependency Tree

<img src="media/dependency_tree.drawio.png" />

# ROS2 Integration

## Packages

Located in `ros2_ws/src/`

### pluto_rviz_plugins

Contains an rviz2 plugin to visualize pluto better than with the default plugins.

Run `rviz2 -d config/pluto.rviz` to visualize robot state, its (estimated) frame in the world and the planned swing trajectories.

### pluto_controllers

Contains a ros2 control controller wrapper of the walk system.

## Topics

These are the topics interacted with by the `ros_communicator`

(If you're on the Github repository page and this doesn't render correctly, try viewing this file from the file explorer)

### Subscriptions

<sub>

| Topic | Type | Info | 
|-|-|-|
|`cmd_vel_stamped`|`geometry_msgs/msg/TwistStamped`| command velocities (linear xy, angular z)|
|`cmd_pose`|`geometry_msgs/msg/PoseStamped`| target roll and pitch + body height over ground as z translation|
|`gait_duration`|`std_msgs/msg/Float64`| duration of one gait period|
|`gait_mode`|`std_msgs/msg/String`| locomotion mode, e.g. stand, walk, trot|

</sub>

### Publishers

<sub>

| Topic | Type | Info | 
|-|-|-|
|`available_gait_types`|`std_msgs/msg/String`|list of supported gait modes, delimited by double colons|
|`debug/walk_system_time`|`std_msgs/msg/Float64`|The walk system's internal clock time|
|`debug/gait_times`|`std_msgs/msg/Float64MultiArray`|current time of legs in gait periods, only for static walk|
|`debug/swing_paths/(FL, FR, BL, BR)`|`nav_msgs/msg/Path`|sampled planned swing trajectory paths, only for dynamic walk|
|`debug/target_foot_trajectories`|`trajectory_msgs/msg/MultiDOFJointTrajectory`|target foot motion in base_link frame|
|`debug/current_foot_trajectories`|`trajectory_msgs/msg/MultiDOFJointTrajectory`|current foot motion in base_link frame|
|`debug/joint_control/positions`|`std_msgs/msg/Float64MultiArray`|motor PD target positions|
|`debug/joint_control/velocities`|`std_msgs/msg/Float64MultiArray`|motor PD target velocities|
|`debug/joint_control/feed_forward_torques`|`std_msgs/msg/Float64MultiArray`|motor PD feed forward torques|
|`debug/joint_control/Kp_values`|`std_msgs/msg/Float64MultiArray`|motor PD propotional constants|
|`debug/joint_control/Kd_values`|`std_msgs/msg/Float64MultiArray`|motor PD derivative constants|
|`debug/mpc/frame_duration`|`std_msgs/msg/Float64`|time it took for mpc frame to compute|
|`debug/mpc/ground_forces`|`geometry_msgs/msg/PoseArray`|computed ground reaction forces for stance feet|
|`debug/mpc/iteration_count`|`std_msgs/msg/Int32`|number of iterations QP solver went through|
|`joint_states`|`sensor_msgs/msg/JointState`|current joint angles for robot state publisher|
|`/tf`|`tf2_msgs/msg/TFMessage`|frame transforms (chassis -> base_link and base_link -> world_estimate)|

</sub>

# TODO
- copy steadywin driver from ros2 hardware interface
- make imu message based and let walk system handle it