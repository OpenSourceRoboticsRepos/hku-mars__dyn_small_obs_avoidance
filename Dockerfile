# dyn_small_obs_avoidance (RAL 2021, "Avoiding Dynamic Small Obstacles With Onboard
# Sensing and Computation on Aerial Robots"): FAST_LIO + livox_ros_driver +
# path_searching (time-accumulated KD-tree + kinodynamic A*) + path_planning,
# ROS Melodic, CPU only, headless (no rviz).
#
# Build:
#   docker build --progress=plain -t osrr/hku-mars__dyn_small_obs_avoidance:demo .
#
# Default demo (~1.5 min): the authors' planner node (path_planning_node + the
# demo.launch search parameters) is fed a synthetic ray-cast Avia-like LiDAR scene in
# camera_init at 50 Hz and a simulated UAV follows each planned trajectory, 9 m goal.
# Scenarios: bars20mm (two 20 mm bars), bars_forest (8 bars of 20/40 mm), raised_bar
# (a 20 mm bar appears 2.5 m ahead, paper Sec. V-A) and two stress tests with a thrown
# ball (bars_ball, thrown_ball; reported, not part of PASS). Prints per-episode
# success, clearance, number of (re)plans, search time and KD-tree update time, ending
# with "[demo] RESULT: PASS|FAIL":
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 osrr/hku-mars__dyn_small_obs_avoidance:demo
#
# FAST_LIO smoke test (feature_extract + laserMapping from mapping_avia.launch,
# fed a synthetic 20 s Livox Avia CustomMsg + IMU bag of a room with pillars, played
# with --clock; checks /cloud_registered + /kd_pointcloud are produced and the
# FAST_LIO odometry (/mavros/odometry/out) RMSE vs ground truth is < 0.5 m; ~2.5 min):
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 osrr/hku-mars__dyn_small_obs_avoidance:demo \
#       /ws/src/dyn_small_obs_avoidance/docker/run_fastlio_smoke.sh
#
# Authors' rosbags (README section 3.2, Google Drive folder) are no longer public
# (HTTP 404; GitHub issue #3). With a Livox Avia bag of your own:
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=362 -v <data>:/data osrr/hku-mars__dyn_small_obs_avoidance:demo \
#       bash -c 'source /ws/devel/setup.bash && roslaunch /ws/src/dyn_small_obs_avoidance/docker/headless.launch & sleep 5; \
#                rosbag play /data/<bag>.bag'
#
# The ROS master runs on port 11300+ROS_DOMAIN_ID (11662 for ROS_DOMAIN_ID=362).

FROM ros:melodic-perception-bionic

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        git cmake build-essential libeigen3-dev libpcl-dev libopencv-dev \
        libapr1-dev python-dev python-numpy python-matplotlib \
        ros-melodic-pcl-ros ros-melodic-pcl-conversions ros-melodic-tf \
        ros-melodic-eigen-conversions ros-melodic-rosbag \
    && rm -rf /var/lib/apt/lists/*

# Livox-SDK (needed by livox_ros_driver; its CMakeLists would otherwise git-clone
# the moving master at configure time)
RUN git clone https://github.com/Livox-SDK/Livox-SDK.git /opt/Livox-SDK \
    && cd /opt/Livox-SDK && git checkout v2.3.0 \
    && cd build && cmake .. && make -j3 && make install && rm -rf /opt/Livox-SDK

COPY . /ws/src/dyn_small_obs_avoidance
WORKDIR /ws
# message headers first: fast_lio's targets do not declare the dependency on the
# generated fast_lio/States.h and livox_ros_driver/CustomMsg.h (parallel-build race)
RUN . /opt/ros/melodic/setup.sh \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release \
         livox_ros_driver_generate_messages_cpp fast_lio_generate_messages_cpp \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release

RUN chmod +x /ws/src/dyn_small_obs_avoidance/docker/*.sh /ws/src/dyn_small_obs_avoidance/docker/*.py
CMD ["/ws/src/dyn_small_obs_avoidance/docker/run_demo.sh"]
