---
venue: RAL
year: 2021
repo: hku-mars__dyn_small_obs_avoidance
url: https://github.com/hku-mars/dyn_small_obs_avoidance
commit: 9d25dd6
paper: Avoiding Dynamic Small Obstacles With Onboard Sensing and Computation on Aerial Robots
languages: C++, Python
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/sim_world.py, docker/summarize.py, docker/planner.launch, docker/headless.launch, docker/run_fastlio_smoke.sh, docker/gen_livox_bag.py, docker/record_odom.py, docker/eval_smoke.py
base_image: ros:melodic-perception-bionic
gpu_required: "no"
data: "synthetic (ray-cast Avia-like scans generated in the container); the authors' demo rosbags (Google Drive folder) return HTTP 404"
demo: "closed-loop synthetic flights of the paper's planner (time-accumulated KD-tree + kinodynamic A*) past 20 mm bars, a suddenly raised bar and a thrown ball; plus FAST_LIO + planner on a synthetic Livox Avia/IMU bag"
run_command: "docker build -t osrr/hku-mars__dyn_small_obs_avoidance:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 osrr/hku-mars__dyn_small_obs_avoidance:demo"
result: partial
result_detail: "synthetic closed loop: 4/5 flights (9 m goal, 2 m/s) collision-free (two 20 mm bars, 8-bar forest, raised 20 mm bar, bars+ball), thrown ball crossing at 5 m/s hit; search 1.1-6.1 ms mean (paper 12 ms), KD-tree update 2.1-2.7 ms at 48-49 Hz (paper 1 ms, 50 Hz); FAST_LIO on synthetic Avia bag 1.2-1.7 ms/scan, RMSE 0.15-0.34 m; real bags unavailable"
fixes: "Livox-SDK v2.3.0 installed in the image (driver CMake would git-clone master at configure time); generate livox_ros_driver/fast_lio message headers before the full catkin_make (missing add_dependencies); headless launch files without rviz/Livox driver; synthetic world + trajectory follower replacing PX4/demo_node; use_sim_time for FAST_LIO (stamps odometry with ros::Time::now()); MPLBACKEND=Agg for laserMapping's matplotlib plot at exit"
image_size: 2.55 GB
build_minutes: 3
work_minutes: 80
date: "2026-12-07"
---

## Summary

ROS 1 catkin source folder with FAST_LIO (early version with ikd-Tree), livox_ros_driver,
`path_searching` (time-accumulated KD-tree map + kinodynamic A*) and `path_planning`
(the replanning node). Built in a ROS Melodic image (CPU-only, headless). The authors'
demo rosbags are no longer downloadable (Google Drive folder returns 404; GitHub issue #3
reports the same), and the demo launch needs a real Livox Avia, PX4/MAVROS and an external
trajectory tracker (`demo_node`, not in the repo), so `roslaunch path_planning demo.launch`
is not a self-contained simulation. I therefore wrote two synthetic tests:

1. **Default demo** (`docker/run_demo.sh`): the unmodified `path_planning_node`, with the
   search parameters of `demo.launch`, flies in closed loop through a ray-cast LiDAR world
   (`docker/sim_world.py`). The world gives an Avia-like scan (70.4 x 77.2 deg FOV,
   240 kpts/s, 50 Hz, 2 cm noise), registered in `camera_init` like FAST_LIO's
   `/cloud_registered`, plus odometry, and a UAV that follows each planned trajectory
   exactly. It measures goal reaching, clearance to the true obstacle surfaces, number of
   (re)plans, search time and KD-tree update latency and rate.
2. **FAST_LIO smoke test** (`docker/run_fastlio_smoke.sh`): a synthetic Livox CustomMsg
   (6 lines) + IMU bag of a room with pillars goes through `mapping_avia.launch` and the
   planner. The odometry is compared with ground truth.

Both run and print PASS. The planning and KD-tree timings are in the paper's range. The
result is `partial`: no real sensor data, real flights cannot be reproduced, and the
thrown-ball stress case collides.

## Repository

- `livox_ros_driver/`: Livox driver + `CustomMsg`; needs Livox-SDK (`liblivox_sdk_static.a`).
- `FAST_LIO/`: `loam_feat_extract` (lidar_type 1 = Livox CustomMsg on `/livox/lidar`),
  `loam_laserMapping` (IMU on `/livox/imu`; publishes `/cloud_registered` and odometry
  directly on `/mavros/odometry/out`).
- `path_searching/src/kinodynamic_astar.cpp`: `setKdtree` (H = 50 scans per tree, N = 2
  trees, 0.1 m voxel filter), `isSafe` (nearest neighbour in both trees, 0.45 m safe distance),
  kinodynamic A* search.
- `path_planning/src/path_planning.cpp`: on each cloud, KD-tree update + safety check of every
  40th trajectory sample; replans from the trajectory index reported on
  `/demo_node/trajectory_time_index`; publishes `/search_node/trajectory_position`.
- Launch: `path_planning/launch/demo.launch` (FAST_LIO + Livox driver + rviz + planner),
  `demo_withNOlidar.launch` (rviz + planner).

## Steps

1. Read README/launch/sources. Triage: no deep learning, no upstream Docker. The demo needs a
   real LiDAR or the authors' bags.
2. Bags: `gdown --no-cookies --json` on the README's Drive folder gave
   `Failed to retrieve folder contents ... (status code 404)`, and a plain `curl` gave
   `Error 404`. GitHub issue #3 ("the demos rosbag can't be downloaded") has had no answer
   since 2024. No other public copy is linked.
3. Dockerfile on `ros:melodic-perception-bionic` (Ubuntu 18.04, as the README requires),
   with apt PCL/OpenCV/python-dev/matplotlib and Livox-SDK v2.3.0 built into /usr/local.
   First build failed:
   `FAST_LIO/include/common_lib.h:8:10: fatal error: fast_lio/States.h: No such file or directory`.
   `catkin_make --pkg livox_ros_driver` does not help because fast_lio's own targets lack the
   dependency on their generated messages. Fix: `catkin_make livox_ros_driver_generate_messages_cpp
   fast_lio_generate_messages_cpp`, then the full `catkin_make -j3`. The build then succeeded
   (catkin about 55 s).
4. Synthetic closed loop (`sim_world.py`). First run: the bars were avoided but the episode
   timed out at x = 8.53 m for a 9 m goal. The kinodynamic A* stops at "near end"
   (tolerance ceil(1/resolution) = 10 cells = 1 m) and the node never plans the last
   segment. The episode now ends when the last trajectory has been flown, and the goal
   counts as reached within that 1 m terminal tolerance (final distances 0.36-0.86 m). I also
   fixed a numpy-bool JSON error and added a `raised_bar` scenario (paper Sec. V-A: a 20 mm
   bar raised into the corridor; here it appears 2.5 m ahead).
5. FAST_LIO smoke test. Generator `gen_livox_bag.py`: 6 continuous Lissajous-like scan
   lines with per-point offset_time and tag 0x10, 200 Hz IMU in g, 3 s static then smooth
   motion. Problems and fixes:
   - The planner never got odometry before the goal. Fix: publish the goal 6 s into the bag.
   - Odometry stamps were wall time: laserMapping stamps with `ros::Time::now()`. Fix:
     `use_sim_time` + `rosbag play --clock`.
   - With the first, sparse room, FAST_LIO sometimes drifted 1-2 m in y during the static
     phase (RMSE 0.8-2.3 m in 3 of 4 runs). Fix: more pillars in the scene. Afterwards five
     runs gave RMSE 0.146 / 0.217 / 0.336 / 0.209 / 0.217 m. The pass threshold is RMSE
     < 0.5 m. The RMSE includes the odometry stamp lag; the synthetic scan pattern is only
     an approximation of the Avia rosette.
6. Final image rebuilt from the tracked files plus the replication files. Final runs below.

## Result

Default demo (`docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 osrr/hku-mars__dyn_small_obs_avoidance:demo`),
host load average 12.1 / 9.4 / 7.6 at start (16 cores, shared), container limited to 3 CPUs:

```
[demo] scenario     success goal  clear[m]  plans  search[ms]  search max   kd upd[ms]/Hz  fails
[demo] bars20mm     True    True  0.522     5      2.72        6.02         2.11/49        0
[demo]   final distance to goal 0.45 m, flight time 8.4 s
[demo] bars_forest  True    True  0.409     1      6.07        6.07         2.72/48        0
[demo]   final distance to goal 0.36 m, flight time 6.51 s
[demo] raised_bar   True    True  0.441     4      2.47        6.00         2.30/48        0
[demo]   final distance to goal 0.86 m, flight time 6.5 s
[demo] bars_ball    True    True  0.238     11     1.88        6.50         2.38/49        0
[demo]   final distance to goal 0.55 m, flight time 8.09 s
[demo]   ball: min clearance 0.238 m
[demo] thrown_ball  False   True  -0.041    6      1.14        3.41         2.18/48        0
[demo]   final distance to goal 0.74 m, flight time 6.08 s
[demo]   ball: min clearance -0.041 m
[demo] PASS = every non-stress scenario reaches the goal with >= 0.20 m clearance; ('thrown_ball', 'bars_ball') are stress tests (reported only)
[demo] RESULT: PASS
```

The results matched in three earlier runs, at load 4-7: bars20mm, bars_forest, raised_bar
and bars_ball always collision-free, and thrown_ball always a hit (ball clearance -0.04 to
-0.07 m).

FAST_LIO smoke test (load average 8.0 / 8.6 / 7.4):

```
[smoke] topic /cloud_registered                  946 msgs
[smoke] topic /kd_pointcloud                     943 msgs
[smoke] topic /laser_cloud_flat                  998 msgs
[smoke] topic /mavros/odometry/out               946 msgs
[smoke] FAST_LIO odometry: 946 poses, GT path 9.32 m, position RMSE 0.217 m, max 0.341 m, final error 0.326 m
[smoke] FAST_LIO laserMapping running-average time per scan: 1.70 ms (last of 1892 scans)
[smoke] RESULT: PASS
```

Comparison with the paper (Sec. V-C, Intel i7-8550U onboard, 7 m target in a forest:
17 ms total = 4 ms state estimation and mapping + 1 ms time-accumulated KD-tree update +
12 ms kinodynamic A*; 50 Hz scans; "up to 50 Hz replanning"; 20 mm bars at 2 m/s):

| quantity | paper | here (synthetic, 3 CPUs of a loaded desktop host) |
|---|---|---|
| KD-tree update per scan | 1 ms (< 5 ms) | 2.1-2.7 ms mean, p95 about 3.5 ms (includes ROS transport, 20 m cutoff, voxel filter) |
| scans processed | 50 Hz | 48-49 Hz of 50 Hz sent |
| kinodynamic A* search | 12 ms (7 m target) | 1.1-6.1 ms mean, max 6.5 ms (9 m target, simpler scenes) |
| FAST_LIO mapping | 4 ms | 1.2-1.7 ms/scan (synthetic room, 4800 pts/scan; feature extraction not included) |
| 20 mm bars at 2 m/s | avoided (real flights) | avoided: static bars, 8-bar forest, bar raised 2.5 m ahead |

Replanning is event-triggered (only when the current trajectory becomes unsafe), as the
paper says: 1-11 plans per 6-8 s flight here.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__dyn_small_obs_avoidance.git
cd hku-mars__dyn_small_obs_avoidance
docker build --progress=plain -t osrr/hku-mars__dyn_small_obs_avoidance:demo .
# closed-loop synthetic planner demo (~1.5 min), ends with [demo] RESULT: PASS|FAIL
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 osrr/hku-mars__dyn_small_obs_avoidance:demo
# single scenarios: bars20mm bars_forest raised_bar bars_ball thrown_ball
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 osrr/hku-mars__dyn_small_obs_avoidance:demo \
    /ws/src/dyn_small_obs_avoidance/docker/run_demo.sh raised_bar
# FAST_LIO + planner on a generated synthetic Livox Avia bag (~2.5 min), ends with [smoke] RESULT
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 osrr/hku-mars__dyn_small_obs_avoidance:demo \
    /ws/src/dyn_small_obs_avoidance/docker/run_fastlio_smoke.sh
# with a real Livox Avia bag (/livox/lidar CustomMsg + /livox/imu), if you have one (untested: no bag was available):
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 -v <data>:/data osrr/hku-mars__dyn_small_obs_avoidance:demo \
    bash -c 'source /ws/devel/setup.bash && export ROS_MASTER_URI=http://localhost:11662 && \
             roscore -p 11662 & sleep 3; roslaunch /ws/src/dyn_small_obs_avoidance/docker/headless.launch & sleep 5; \
             rosbag play /data/<bag>.bag'
```

Add `-v <out>:/tmp/demo` (or `/tmp/smoke`) to keep the per-scenario planner and world logs.

## Limitations / notes

- The authors' rosbags are unavailable (Drive 404), so no real sensor data was processed.
  The real-flight results (Sec. V-A/B: corridor with a hand-raised 20 mm bar, forest
  branches, hillside) cannot be reproduced. The paper reports no success rates and has no
  benchmark table to compare against.
- The world is synthetic and idealised: perfect trajectory tracking (no PX4, no dynamics),
  a ray-cast scan with random rays instead of the Avia rosette, and a flat ground.
  The trajectory tracker `demo_node` that the planner expects on
  `/demo_node/trajectory_time_index` is not in the repository; `sim_world.py` stands in for it.
- `thrown_ball` (r = 0.1 m ball crossing at 5 m/s, timed to meet the UAV) is a deliberately
  adversarial stress case. The ball is inside the FOV for only about 0.4 s before the
  crossing, and the planner checks only every 40th trajectory sample (0.4 s apart). The
  planner replans but the UAV is still hit. The paper does not claim avoidance of thrown
  objects, only of suddenly appearing or moving thin obstacles at 2 m/s.
- Goal reaching uses the A* terminal tolerance (1 m). The node stops planning once a
  "near end" trajectory is found, so the UAV ends 0.36-0.86 m from the goal.
- In `bars_forest` the closest approach to a bar (0.409 m) is slightly below `SAFE_DIST`
  (0.45 m). The safety check only samples the trajectory, and the clearance is measured to
  the true bar surface.
- In the smoke test, the planner's `KINODYNAMIC SEARCH TIME` is measured on the bag's
  simulated `/clock` (10 ms granularity), so it is not meaningful there. Use the default
  demo for planner timings. The FAST_LIO odometry RMSE varied from 0.15 to 0.34 m over
  five runs on the final scene. In some runs on an earlier, sparser scene it drifted.
- All timings come from 3 CPUs of a shared 16-core desktop under load (load averages 4-12),
  not from the paper's onboard i7-8550U. CPU-only, no GPU needed.
- Upstream issue: in `path_planning.cpp` `setStart`, `start_vel(1) = vz` overwrites vy, so
  the start velocity z is never set. Upstream files were left unchanged.
