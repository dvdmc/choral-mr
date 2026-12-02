#!/bin/bash
# Show a saved plan in RViz (no solving), for figures.
#   [TASK_SCALE=0.005] bash show_plan.bash <map> <plan.json> [agents config, default 4]
# TASK_SCALE: task label size as a fraction of the map width (default 0.015).
# Example:
#   bash show_plan.bash park /root/results/paper_20261202/final/ground_risk_4/park/plan_het_two.json
# Publishes the map (/grid_map_out, frame "map"), the tasks, the PRM and the
# plan (/tasks_markers, frame "earth", namespace hetPath) until Ctrl+C.
# Path colours follow the vehicle order of config_<agents>agents.yml; for 4
# agents (A, A, G, G): red = aerial 1, blue = aerial 2, green = ground 1,
# yellow = ground 2.
set -e
map="$1"; plan="$2"; agents="${3:-4}"
source /opt/ros/jazzy/setup.bash
source /root/aerostack2_ws/install/setup.bash
source /root/choral_ws/install/setup.bash
export LD_LIBRARY_PATH=/opt/or-tools/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}
# The map is in frame "map", the markers in "earth": identity transform.
ros2 run tf2_ros static_transform_publisher --frame-id earth --child-frame-id map &
tf_pid=$!
trap 'kill $tf_pid 2>/dev/null' EXIT
ros2 launch mr_het_coord_ros mr_coord_virtual.launch \
  map:="$map" num_agents:="$agents" plan_filename:="$plan" \
  results_path:=/tmp/show_plan/ task_marker_scale:="${TASK_SCALE:-0.015}"
