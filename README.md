# Pluto
Central repository for our second quadruped robodog "Pluto"

## READ MORE ON THE [WIKI](https://github.com/wggRobotic/Team-Docs/wiki/Pluto-%E2%80%93-Rescue-Quadruped)

# Usage
## Simulation
```
python3 config/launch_sim.py [-mpc] [-debug]
```

# Setup

## Native

In the rootfolder of this repo, run the build script for release build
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

```
docker compose build
```
```
docker compose up
```

# Debugging
This repo contains a launch.json with GDB for the VSCode Debugger
Start with F5 or in the debug section