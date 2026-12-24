# Replication image for "Obstacle avoidance using Raycasting and Riemannian
# Motion Policies at kHz rates for MAVs" (ICRA 2023, ethz-asl/reactive_avoidance).
#
# CUDA 11.1 (supports sm_86) + ROS Noetic (apt) + catkin_tools. Builds the
# `rmpcpp` and `rmpcpp_planner` catkin packages with nvblox (Isarm fork, branch
# `public`, the repo's submodule) for sm_86 (RTX 30xx). Override with
# --build-arg CUDA_ARCH=<cc>, e.g. 75 or 89.
#
# Build:
#   docker build --progress=plain -t osrr/ethz-asl__reactive_avoidance:demo .
# Run the demo (needs an NVIDIA GPU; there is no CPU-only path, nvblox is CUDA):
#   docker run --rm --gpus all --name osrr_rmpraycast osrr/ethz-asl__reactive_avoidance:demo
# Demo options (env): OBSTACLES="50 100 200" N_RUNS=10 POLICIES="1 0"
#   (policy 1 = raycasting RMP on GPU, the paper's method; 0 = ESDF RMP baseline)
# Results are written to /results inside the container (mount -v $PWD/out:/results).

FROM nvidia/cuda:11.1.1-devel-ubuntu20.04

ARG CUDA_ARCH=86
ENV DEBIAN_FRONTEND=noninteractive TZ=Etc/UTC

RUN apt-get update && apt-get install -y --no-install-recommends \
        curl gnupg2 lsb-release ca-certificates git build-essential cmake \
        libgoogle-glog-dev libgflags-dev libgtest-dev libboost-program-options-dev \
        libeigen3-dev python3-dev python3-numpy \
    && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
         -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
         > /etc/apt/sources.list.d/ros1.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-roscpp ros-noetic-dynamic-reconfigure ros-noetic-eigen-conversions \
        ros-noetic-sensor-msgs ros-noetic-nav-msgs ros-noetic-geometry-msgs \
        ros-noetic-trajectory-msgs ros-noetic-visualization-msgs \
        python3-catkin-tools \
    && rm -rf /var/lib/apt/lists/*

# catkin workspace: the upstream CMakeLists copies the binary to
# <ws>/src/rmpcpp/rmpcpp_planner/build, so the repo must be checked out as src/rmpcpp.
WORKDIR /ws/src
RUN git clone https://github.com/catkin/catkin_simple.git \
    && cd catkin_simple && git checkout 0e62848b12da76c8cc58a1add42b4f894d1ac21e && cd .. \
    && git clone https://github.com/ethz-asl/eigen_catkin.git

COPY . /ws/src/rmpcpp
# The nvblox submodule URL is ssh (git@github.com) and has no recorded commit in
# the tree; clone the `public` branch over https at a pinned commit instead.
RUN rm -rf /ws/src/rmpcpp/rmpcpp_planner/nvblox \
    && git clone https://github.com/Isarm/nvblox.git /ws/src/rmpcpp/rmpcpp_planner/nvblox \
    && cd /ws/src/rmpcpp/rmpcpp_planner/nvblox && git checkout 9065b8ec973500d1bbd4abc219558e44b4b55ef6 \
    && touch /ws/src/rmpcpp/rmpcpp_ros/CATKIN_IGNORE /ws/src/rmpcpp/rmpcpp_lidar_sim/CATKIN_IGNORE \
    && sed -i "s/SET(CMAKE_CUDA_ARCHITECTURES 61)/SET(CMAKE_CUDA_ARCHITECTURES ${CUDA_ARCH})/; s/-arch=sm_61/-arch=sm_${CUDA_ARCH}/" \
         /ws/src/rmpcpp/rmpcpp_planner/CMakeLists.txt

WORKDIR /ws
RUN . /opt/ros/noetic/setup.sh \
    && catkin init \
    && catkin config --extend /opt/ros/noetic -DCMAKE_BUILD_TYPE=Release \
         -DBUILD_TESTS=OFF -DBUILD_EXPERIMENTS=OFF \
         "-DCMAKE_CUDA_FLAGS=-gencode=arch=compute_${CUDA_ARCH},code=sm_${CUDA_ARCH} -gencode=arch=compute_${CUDA_ARCH},code=compute_${CUDA_ARCH}" \
    && catkin build -j3 --no-status rmpcpp rmpcpp_planner

COPY docker/run_demo.sh docker/summarize.py /opt/demo/
RUN chmod +x /opt/demo/run_demo.sh
CMD ["/opt/demo/run_demo.sh"]
