#!/bin/bash
# Closed-loop synthetic demo of the paper's planner (see docker/sim_world.py).
# Usage: run_demo.sh [scenario ...]   (default: bars20mm bars_forest raised_bar bars_ball thrown_ball)
set -u
source /ws/devel/setup.bash
DOMAIN=${ROS_DOMAIN_ID:-362}
export ROS_MASTER_URI=http://localhost:$((11300 + DOMAIN))
export ROS_HOSTNAME=localhost
OUT=${OUT:-/tmp/demo}; mkdir -p "$OUT"
D=/ws/src/dyn_small_obs_avoidance/docker
SCEN=("$@"); [ ${#SCEN[@]} -eq 0 ] && SCEN=(bars20mm bars_forest raised_bar bars_ball thrown_ball)

roscore -p $((11300 + DOMAIN)) > "$OUT/roscore.log" 2>&1 &
CORE=$!
for i in $(seq 30); do rostopic list >/dev/null 2>&1 && break; sleep 0.5; done
echo "[demo] ROS master on $ROS_MASTER_URI; scenarios: ${SCEN[*]}"

for s in "${SCEN[@]}"; do
  rosparam delete /search >/dev/null 2>&1
  roslaunch "$D/planner.launch" > "$OUT/planner_$s.log" 2>&1 &
  PL=$!
  sleep 3
  python "$D/sim_world.py" _scenario:=$s __name:=sim_world 2>"$OUT/sim_$s.err" | tee "$OUT/sim_$s.log" | grep '^\[sim\]'
  kill -INT $PL; wait $PL 2>/dev/null
done
kill -INT $CORE; wait $CORE 2>/dev/null

python "$D/summarize.py" "$OUT" "${SCEN[@]}"
