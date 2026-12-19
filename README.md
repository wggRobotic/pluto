# Pluto
__Central repository for our second quadruped robodog "Pluto"__

## READ MORE ON THE [WIKI](https://github.com/wggRobotic/Team-Docs/wiki/Pluto-%E2%80%93-Rescue-Quadruped)

This repo contains all the software of pluto's walking system as well as a simulation in mujoco. Commands and debugging data are sent and available through ros2 topics.

<img width="48%" src="media/rviz.png" /> <img width="48%" src="media/mujoco.png" />

# Usage

__ros2_robot_state_publisher__
```
python3 launch/rsp.py
```

__Simulation__
```
python3 launch/sim.py
```
| Flag | Description | 
|------|-------------|
| `-d`, `-debug` | Launch from debug build |
| `-mpc` | Start mpc/swing control system instead of joint position system |
| `-p`, `-pause` | Start paused |
| `-s factor`, `-slowdown factor` | Run the simulation slowed down by `factor`|

# Setup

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
Look into the dockerfile for how to install the dependecies

- Eigen3 `sudo apt install -y libeigen3-dev libopencv-dev`
- https://github.com/strasdat/Sophus.git
- https://github.com/ros/urdfdom_headers
- https://github.com/ros/urdfdom
- https://github.com/google-deepmind/mujoco
- https://github.com/coin-or/qpOASES.git
- pybind11 `sudo pip3 install "pybind11[global]" --break-system-packages`

## Docker
Build
```
docker compose build
```
and run
```
docker compose run sim
```
If you dont wanna change the launch flags in the `docker-compose.yaml`, you can also do
```
docker compose run sim python3 launch/sim.py
```
and add the flags you want.

# Debugging
This repo contains a `.vscode/launch.json` with GDB for the VSCode Debugger. 
Start with F5 or in the debug section in the left sidebar.