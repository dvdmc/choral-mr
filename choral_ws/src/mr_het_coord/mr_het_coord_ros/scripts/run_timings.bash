#!/bin/bash
# Table 2 timings: PRM construction, distance matrix (A* between all task
# pairs) and heterogeneous cost matrices (safety cost and hazard, both per
# direction), from the TIMING lines of the node log. One launch at a time on
# an idle machine, RUNS per map; Het. only, G,A team, two budgets, the solver
# limited to 1 s (the solver time is not part of Table 2).
#   RUN_ID=<id> [RUNS=5] [MAPS="forest orchard park cave"] bash run_timings.bash
# Output: /root/results/<RUN_ID>/timings/<map>_run<i>/log.txt
# Summary: paper/make_outputs.bash (analysis/table_timings.py)
set -u
RUN_ID="${RUN_ID:?set RUN_ID}"
RUNS="${RUNS:-5}"
MAPS="${MAPS:-forest orchard park cave}"
ROOT=/root/results/$RUN_ID/timings
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-95}"
set +u
source /opt/ros/jazzy/setup.bash
source /root/aerostack2_ws/install/setup.bash
source /root/choral_ws/install/setup.bash
export LD_LIBRARY_PATH=/opt/or-tools/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}
set -u

busy=$(pgrep -fc "lib/mr_het_coord_ros/mr_het_" || true)
[ "$busy" -gt 0 ] && echo "WARNING: $busy planner processes already running (timings not on an idle machine)"

for map in $MAPS; do
  for i in $(seq 1 "$RUNS"); do
    out="$ROOT/${map}_run$i"
    mkdir -p "$out"
    echo "=== $(date +%T) $map run $i"
    timeout -s INT 900 ros2 launch mr_het_coord_ros mr_coord_virtual.launch \
      map:="$map" num_agents:=2 results_path:="$out/" exit_when_done:=true \
      budget_mode:=two min_success_prob:=0.9 time_budget_slack:=3.0 \
      solver_seconds_override:=1 run_hom:=false > "$out/log.txt" 2>&1
    grep -E "TIMING" "$out/log.txt" | sed 's/.*\]: //'
  done
done
echo "=== $(date +%T) done"
