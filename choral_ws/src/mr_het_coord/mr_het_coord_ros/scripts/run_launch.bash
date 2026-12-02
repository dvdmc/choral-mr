#!/bin/bash
# One batch launch of the virtual planner (Hom. and Het.), inside the container:
#   bash run_launch.bash <out_dir> <map> <agents> [launch args...]
# <agents> selects config/config_<agents>agents.yml (2, 4, g2a0, g1a3, ...).
# Extra launch args are passed to mr_coord_virtual.launch (e.g. run_hom:=false,
# budget_mode:=none, lambda_bad_trav_override:=5.0).
#
# Environment: P_MIN (default 0.9), SLACK (time-budget slack s, default 3.0),
# SOLVER_SECONDS (> 0 replaces the solver time limit of the agents config),
# PHASE1_MAX_SECONDS (upper bound on phase 1 of the budget search, 0: half of
# the time limit), ROS_DOMAIN_ID (parallel launches use one domain each).
#
# Output in <out_dir>: results.csv (per robot), results_team.csv (team worst
# case), plan_*.json, config_*.json (resolved parameters) and the console log
# log_<map>_<agents>.txt. A launch whose log already reports the Het. result
# is skipped, so an interrupted run can be resumed. A launch that hangs is
# stopped after LAUNCH_TIMEOUT s and retried once.
set -u
out="${1:?usage: run_launch.bash <out_dir> <map> <agents> [launch args...]}"
map="${2:?map}"
n="${3:?agents}"
shift 3

set +u  # the ROS setup scripts reference unset variables
source /opt/ros/jazzy/setup.bash
source /root/aerostack2_ws/install/setup.bash
source /root/choral_ws/install/setup.bash
set -u
# OR-Tools is installed in /opt/or-tools, which is not in the loader path
export LD_LIBRARY_PATH=/opt/or-tools/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}

P_MIN="${P_MIN:-0.9}"
SLACK="${SLACK:-3.0}"
SOLVER_SECONDS="${SOLVER_SECONDS:--1}"
PHASE1_MAX_SECONDS="${PHASE1_MAX_SECONDS:-0}"
LAUNCH_TIMEOUT="${LAUNCH_TIMEOUT:-$(( 900 + 2 * (SOLVER_SECONDS > 0 ? SOLVER_SECONDS : 0) ))}"

# Het. reports its team result or that no route set satisfies the budgets
finished() { grep -qE "_het[a-z_]*\] TEAM|No solution" "$1" 2>/dev/null; }
# Kills the planner and map nodes of this ROS domain only (a map node left from
# an interrupted launch would publish its map to the next one)
kill_stray() {
  local p
  for p in $(pgrep -f "lib/mr_het_coord_ros/mr_het_"); do
    tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -qx "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" && kill -9 "$p"
  done
}

mkdir -p "$out"
log="$out/log_${map}_${n}.txt"
if finished "$log"; then
  echo "=== $(date +%T) $out map=$map agents=$n: already done, skipped"
  exit 0
fi
for attempt in 1 2; do
  echo "=== $(date +%T) $out map=$map agents=$n $* (attempt $attempt)"
  kill_stray
  timeout -s INT "$LAUNCH_TIMEOUT" ros2 launch mr_het_coord_ros mr_coord_virtual.launch \
    map:="$map" num_agents:="$n" results_path:="$out/" exit_when_done:=true \
    min_success_prob:="$P_MIN" time_budget_slack:="$SLACK" \
    solver_seconds_override:="$SOLVER_SECONDS" phase1_max_seconds:="$PHASE1_MAX_SECONDS" \
    "$@" > "$log" 2>&1
  kill_stray
  finished "$log" && break
  echo "    no result (timeout or crash)"
done
grep -E "No solution|infeasible|TEAM" "$log" | sed 's/.*\]: //'
