---
venue: ICRA
year: 2023
repo: ethz-asl__reactive_avoidance
url: https://github.com/ethz-asl/reactive_avoidance
commit: 8e22e81
paper: Obstacle avoidance using Raycasting and Riemannian Motion Policies at kHz rates for MAVs
languages: C++, CUDA, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/summarize.py
base_image: nvidia/cuda:11.1.1-devel-ubuntu20.04
gpu_required: "yes"
data: synthetic
demo: rmpcpp_planner_runtest on seeded random sphere+box nvblox worlds (50/100/200 obstacles, 10 runs each) with the GPU raycasting RMP policy and the ESDF RMP baseline; summary table + PASS/FAIL
run_command: docker build -t osrr/ethz-asl__reactive_avoidance:demo . && docker run --rm --gpus all osrr/ethz-asl__reactive_avoidance:demo
result: success
result_detail: "RTX 3090: raycasting RMP reached the goal in 9/10, 8/10, 4/10 runs (50/100/200 obstacles) at ~6.7-7.2k integration steps/s (kHz); ESDF baseline 3/10, 1/10, 0/10"
fixes: nvblox submodule has ssh URL and no recorded commit (cloned Isarm/nvblox public@9065b8e over https); CUDA arch hard-coded to sm_61 (set to 86 and passed explicit -gencode since CMake 3.16 ignores CMAKE_CUDA_ARCHITECTURES); repo checked out as src/rmpcpp for the post-build copy path; rmpcpp_ros/rmpcpp_lidar_sim CATKIN_IGNOREd; nvblox tests/experiments off
image_size: 7.7 GB
build_minutes: 3
work_minutes: 30
date: "2026-12-10"
---

## Summary

The RMP planner with the paper's GPU raycasting obstacle policy (nvblox TSDF) builds in a CUDA 11.1 + ROS Noetic image on the first attempt and runs the authors' own benchmark binary (`rmpcpp_planner_runtest`) headless on the RTX 3090. On seeded random worlds of spheres and boxes, the raycasting policy reaches the goal far more often than the ESDF-gradient baseline. It integrates at about 7,000 steps/s, each step casting 1024 rays, which supports the "kHz rates" claim. There is no CPU-only path, because nvblox and the policy are CUDA.

## Repository

- Catkin packages: `rmpcpp` (header-only RMP library), `rmpcpp_planner` (planner, CUDA policies, benchmark/test harness, ROS lidar node), `rmpcpp_ros` (RViz helpers), `rmpcpp_lidar_sim` (Gazebo/RotorS world for the closed-loop simulation).
- Dependency: nvblox fork `Isarm/nvblox` as a submodule. Its Eigen 3.4 and stdgpu are downloaded at configure time.
- The paper's random-world evaluation is `rmpcpp_planner_runtest`, driven by `eval/run_statistics.py`, whose binary path is hard-coded to the author's home directory.

## Steps

1. Read the README, CMake files and the parser/tester/worldgen sources. The `rmpcpp_planner/nvblox` submodule is empty. `.gitmodules` uses `git@github.com:Isarm/nvblox.git`, and the tree has no gitlink entry, so there is no pinned commit. I used the default `public` branch (HEAD 9065b8e) over https.
2. Wrote `Dockerfile`: `nvidia/cuda:11.1.1-devel-ubuntu20.04` (CUDA 11.1 supports sm_86; nvblox was tested with 10.2 to 11.5), ROS Noetic packages from apt (roscpp, dynamic_reconfigure, eigen_conversions, msgs), catkin_tools, glog/gflags/gtest/Boost, plus `catkin_simple` (pinned) and `eigen_catkin` from source (it uses system Eigen).
3. Fixes applied inside the image only:
   - `rmpcpp_planner/CMakeLists.txt` hard-codes `CMAKE_CUDA_ARCHITECTURES 61` / `-arch=sm_61`. I changed it to `CUDA_ARCH` (86) with sed. Focal's CMake 3.16 ignores `CMAKE_CUDA_ARCHITECTURES`, so I also pass `-DCMAKE_CUDA_FLAGS=-gencode=arch=compute_86,code=sm_86 ...` through `catkin config`.
   - A post-build step copies the binary to `<ws>/src/rmpcpp/rmpcpp_planner/build/`, so the repo is copied to `/ws/src/rmpcpp`.
   - `rmpcpp_ros` and `rmpcpp_lidar_sim` (Gazebo/RViz) get a `CATKIN_IGNORE`; `-DBUILD_TESTS=OFF -DBUILD_EXPERIMENTS=OFF` for nvblox.
4. The build succeeded first time (catkin: 5 packages, `rmpcpp_planner` took about 1 min 40 s). The gflags namespace issue that the README warns about did not appear with the `public` branch.
5. Wrote `docker/run_demo.sh`, which runs `rmpcpp_planner_runtest` for policy 1 (raycasting, GPU) and policy 0 (ESDF) at 50, 100 and 200 obstacles, 10 seeded runs each, with the defaults of `run_statistics.py`: N_sqrt=32, r=2.4, dt=0.06, v_rep_damp=1.2, trunc_dist=1, metric=1, world_type=1. `docker/summarize.py` parses each `stats.txt`. PASS requires that raycasting succeeds in at least 80 % of runs at the lowest density and that its mean integration rate is at least 1000 steps/s.
6. Ran on the GPU twice (the second run after cosmetic fixes to the summary). The success counts were identical, so the results are deterministic per seed. A run takes about 30 s. nvidia-smi showed no other compute processes, and the temperature peaked around 45 °C.

## Result

```
[demo] policy       obstacles  success  time_ms  steps   steps/s    length_m  density
[demo] raycast-GPU         50     9/10      78.4    593      7239     14.28    0.250
[demo] raycast-GPU        100     8/10     117.1    828      6908     14.54    0.376
[demo] raycast-GPU        200     4/10     174.3   1197      6752     11.69    0.541
[demo] ESDF                50     3/10      11.1    221     20130      9.15    0.250
[demo] ESDF               100     1/10      10.4    206     20544      8.94    0.376
[demo] ESDF               200     0/10       5.5     95     18528      4.13    0.541
[demo] raycasting RMP: 21 successful runs, lowest mean integration rate 6752 steps/s (kHz target: >=1000)
[demo] RESULT: PASS
```

All values are means over all runs. The time and length of ESDF runs are short because they end early in collision or local minima. Per-run output looks like `Success: 65.708ms`. Trajectories (`trajectoryNNN.txt`), world PLYs, `stats.txt` and `stats_full.txt` are written to `/results`.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ethz-asl__reactive_avoidance.git
cd ethz-asl__reactive_avoidance
docker build --progress=plain -t osrr/ethz-asl__reactive_avoidance:demo .      # ~3 min, needs network (ROS apt, nvblox, stdgpu, Eigen)
docker run --rm --gpus all -v $PWD/out:/results osrr/ethz-asl__reactive_avoidance:demo
# options: -e OBSTACLES="50 100 200" -e N_RUNS=10 -e POLICIES="1 0"; other GPUs: --build-arg CUDA_ARCH=75 (etc.)
```

## Limitations / notes

- Only the random-world benchmark was replicated. The closed-loop Gazebo/RotorS MAV simulation (`rmpcpp_lidar_sim`, `rmpcpp_planner_lidarnode`, lidar policy) and real-robot experiments were not built or run. The custom-world (`office.tsdf`) data is not in the repo.
- I did not compare numerically with the paper's tables or figures. Their world densities and run counts differ, and only the qualitative claims were checked: raycasting beats ESDF in success rate, and the integration rate is above 1 kHz.
- The nvblox commit is not pinned by upstream. I used `public@9065b8e`, the default branch at replication time.
- There is no CPU-only path.
