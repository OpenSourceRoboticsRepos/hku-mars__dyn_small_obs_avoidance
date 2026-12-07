# CLAUDE.md

## What this is

`dyn_small_obs_avoidance` (HKU MaRS, RAL 2021, "Avoiding Dynamic Small Obstacles With Onboard
Sensing and Computation on Aerial Robots", arXiv 2103.00406). A ROS 1 catkin source folder with four
packages for a LiDAR (Livox Avia) quadrotor:

- `livox_ros_driver/`: Livox hardware driver and the `CustomMsg`/`CustomPoint` messages (needs Livox-SDK).
- `FAST_LIO/`: early FAST-LIO (feature_extract + laserMapping with ikd-Tree). Publishes the
  registered current scan on `/cloud_registered` (frame `camera_init`) and the odometry
  directly on `/mavros/odometry/out` (stamped with `ros::Time::now()`).
- `path_searching/`: `KinodynamicAstar`, with the paper's **time-accumulated KD-tree** map
  (`setKdtree`: H = `KT_HORIZON` 50 scans per tree, N = `KT_NUM` 2 trees, 0.1 m voxel filter;
  `isSafe`: nearest-neighbour query against both trees, `SAFE_DIST` 0.45 m) and the kinodynamic A*
  search (FAST-Planner style).
- `path_planning/`: `path_planning_node` (`src/path_planning.cpp`). Subscribes `/cloud_registered`,
  `/mavros/odometry/out`, `/goal`, `/demo_node/trajectory_time_index`; on each cloud it updates
  the KD-trees and checks every 40th sample of the current trajectory; if unsafe it replans from
  the trajectory index the tracker reports. Publishes `/search_node/trajectory_position`
  (nav_msgs/Path, 0.01 s per pose), `/kino_path`, `/kd_pointcloud`. Prints
  `KINODYNAMIC SEARCH TIME: <s>` per plan. The trajectory tracker (`demo_node`) and PX4/MAVROS
  are not in this repo.

Launch files: `path_planning/launch/demo.launch` (FAST_LIO + Livox driver + rviz + planner;
needs the real LiDAR) and `demo_withNOlidar.launch` (rviz + planner). Search parameters are in
the launch files' `<rosparam>` blocks.

## Build

ROS Melodic (Ubuntu 18.04), PCL, Eigen, OpenCV, Python 2 dev headers (matplotlibcpp), Livox-SDK
installed in /usr/local. In a catkin workspace:
`catkin_make livox_ros_driver_generate_messages_cpp fast_lio_generate_messages_cpp && catkin_make`
(the first call avoids a parallel-build race: `fast_lio` targets do not depend on the generated
message headers).

## Docker (replication)

- `Dockerfile` (ros:melodic-perception-bionic, Livox-SDK v2.3.0, catkin workspace in /ws).
- `docker/run_demo.sh` (default CMD): closed-loop synthetic demo of the planner, 5 scenarios
  (`bars20mm`, `bars_forest`, `raised_bar`, `bars_ball`, `thrown_ball`), via `docker/sim_world.py`
  (ray-cast Avia-like scans at 50 Hz in `camera_init`, perfect trajectory tracking, clearance to the
  true obstacle surfaces) and `docker/planner.launch` (planner with the demo.launch parameters, no rviz).
  `docker/summarize.py` prints the table and `[demo] RESULT: PASS|FAIL`.
- `docker/run_fastlio_smoke.sh`: `docker/gen_livox_bag.py` writes a synthetic Avia CustomMsg + IMU bag
  (20 s, room with pillars), played with `--clock` through `mapping_avia.launch` + planner;
  `docker/eval_smoke.py` compares the odometry with ground truth (`[smoke] RESULT`).
- `docker/headless.launch`: FAST_LIO + planner without rviz/driver for a real Avia bag.
- ROS master port 11300+ROS_DOMAIN_ID. Run containers with `--cpus=3`.

```
docker build --progress=plain -t osrr/hku-mars__dyn_small_obs_avoidance:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 osrr/hku-mars__dyn_small_obs_avoidance:demo
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 osrr/hku-mars__dyn_small_obs_avoidance:demo \
    /ws/src/dyn_small_obs_avoidance/docker/run_fastlio_smoke.sh
```

The authors' demo rosbags (Google Drive folder in the README) return HTTP 404 (GitHub issue #3).
