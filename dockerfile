FROM ros:jazzy
SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive

RUN apt update -y && apt upgrade -y && apt install -y build-essential cmake git pkg-config

RUN apt install -y libeigen3-dev libopencv-dev

# Sophus

WORKDIR /lib_sources
RUN git clone https://github.com/strasdat/Sophus.git
WORKDIR /lib_sources/Sophus/build
RUN cmake -DBUILD_SOPHUS_TESTS=OFF -DBUILD_EXAMPLES=OFF .. && make install

# urdfdom

WORKDIR /lib_sources
RUN git clone https://github.com/ros/urdfdom_headers.git
WORKDIR /lib_sources/urdfdom_headers/build
RUN cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/lib_sources/urdfdom_headers/install .. && make install

WORKDIR /lib_sources
RUN git clone https://github.com/ros/urdfdom.git
WORKDIR /lib_sources/urdfdom/build
RUN export CMAKE_PREFIX_PATH="/lib_sources/urdfdom_headers/install:$CMAKE_PREFIX_PATH" && \
    cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/lib_sources/urdfdom/install .. && make install

# mujoco

RUN apt install -y libglu1-mesa-dev libglfw3-dev libx11-dev libx11-xcb-dev libxext-dev libxrandr-dev \
    libxinerama-dev libxcursor-dev libxi-dev libxxf86vm-dev libxfixes-dev libxrender-dev libxkbcommon-dev \
    libxkbcommon-x11-dev libwayland-dev wayland-protocols libegl1-mesa-dev libgles2-mesa-dev libglvnd-dev libosmesa6-dev
    
WORKDIR /lib_sources
RUN git clone https://github.com/google-deepmind/mujoco.git mujoco
WORKDIR /lib_sources/mujoco
RUN git checkout 86d5b4407
WORKDIR /lib_sources/mujoco/build
RUN cmake -DCMAKE_BUILD_TYPE=Release -DMUJOCO_SIMULATE_USE_SYSTEM_GLFW=ON .. && make -j3 install

# pybind11
RUN apt install -y python3-pip
RUN pip3 install "pybind11[global]" --break-system-packages

# ros2 libs
RUN apt update
RUN apt install -y ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-xacro ros-jazzy-ros2-control ros-jazzy-rviz2 ros-jazzy-ros-gz

# qpOASES

WORKDIR /lib_sources
RUN git clone  https://github.com/coin-or/qpOASES.git
WORKDIR /lib_sources/qpOASES
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_POSITION_INDEPENDENT_CODE=ON && cmake --build build --config Release && cmake --install build

# project

COPY ./CMakeLists.txt /pluto/CMakeLists.txt
COPY ./src /pluto/src
WORKDIR /pluto

RUN . /opt/ros/jazzy/setup.bash && export CMAKE_PREFIX_PATH="/lib_sources/urdfdom_headers/install:/lib_sources/urdfdom/install:$CMAKE_PREFIX_PATH" && \
    cmake -S . -B build/release -Wno-dev -DCMAKE_BUILD_TYPE=Release && cmake --build build/release --parallel 3

COPY ./ros2_ws/src /pluto/ros2_ws/src
WORKDIR /pluto/ros2_ws
RUN source /opt/ros/jazzy/setup.bash && export CMAKE_PREFIX_PATH="/lib_sources/urdfdom_headers/install:/lib_sources/urdfdom/install:$CMAKE_PREFIX_PATH" && colcon build

RUN apt clean && rm -rf /var/lib/apt/lists/*