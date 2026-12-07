#!/bin/bash
# FAST_LIO (mapping_avia.launch) + path_planning_node on a synthetic Livox Avia bag
# (docker/gen_livox_bag.py): checks that the full onboard pipeline runs headless,
# compares the FAST_LIO odometry (/mavros/odometry/out) with the bag's ground truth,
# and reports FAST_LIO's per-scan time and the planner's search / KD-tree update times.
set -u
source /ws/devel/setup.bash
DOMAIN=${ROS_DOMAIN_ID:-362}
export ROS_MASTER_URI=http://localhost:$((11300 + DOMAIN)) ROS_HOSTNAME=localhost
export MPLBACKEND=Agg
OUT=${OUT:-/tmp/smoke}; mkdir -p "$OUT"; export ROS_LOG_DIR=$OUT/roslog
D=/ws/src/dyn_small_obs_avoidance/docker
DUR=${DUR:-20}
BAG=$OUT/synthetic_avia.bag
[ -f "$BAG" ] || python "$D/gen_livox_bag.py" "$BAG" "$DUR"

roscore -p $((11300 + DOMAIN)) > "$OUT/roscore.log" 2>&1 &
CORE=$!
for i in $(seq 30); do rostopic list >/dev/null 2>&1 && break; sleep 0.5; done
rosparam set /use_sim_time true   # FAST_LIO stamps its odometry with ros::Time::now()
roslaunch fast_lio mapping_avia.launch rviz:=false > "$OUT/fastlio.log" 2>&1 &
FL=$!
roslaunch "$D/planner.launch" > "$OUT/planner.log" 2>&1 &
PL=$!
sleep 4
python "$D/record_odom.py" "$OUT/odom.txt" "$OUT/topics.txt" > "$OUT/record.log" 2>&1 &
REC=$!
sleep 1
rosbag play -q --clock "$BAG" > "$OUT/play.log" 2>&1 &
PLAY=$!
sleep 6   # goal once FAST_LIO is initialised (the planner needs odometry first)
rostopic pub -1 /goal geometry_msgs/PoseStamped \
  '{header: {frame_id: "camera_init"}, pose: {position: {x: 12.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}' >/dev/null &
wait $PLAY
sleep 2
kill -INT $REC; wait $REC 2>/dev/null
kill -INT $PL $FL; wait $PL $FL 2>/dev/null
kill -INT $CORE; wait $CORE 2>/dev/null
python "$D/eval_smoke.py" "$OUT" "$BAG.gt.txt"
