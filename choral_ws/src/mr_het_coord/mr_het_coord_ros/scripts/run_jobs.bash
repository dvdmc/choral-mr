#!/bin/bash
# Virtual experiments of the paper, one launch (run_launch.bash) per job, JOBS
# jobs in parallel, each with its own ROS domain from a lock-protected pool.
# Inside the container (paper/run_experiments.bash sets the paper settings):
#   RUN_ID=<id> [RUN_GROUPS="..."] [JOBS=n] [PIN_CPUS="0 2 4 ..."] bash run_jobs.bash
#
# Groups, named after their output folder in /root/results/<RUN_ID>/:
#   table2_s30     Table 3: Hom. and Het., {G,A; 2G,2A}, all maps
#   table2_rep     Table 3 again (run-to-run variation)
#   ablation_time  Table 3, Het. (vel.): time costs only (alpha = 0), no budgets
#   final          Table 4, accident rates, in final/<scenario>_<team>/<map>/:
#                    default       default rates, 2G,2A (also Figs. 13 and 14)
#                    ground_risk   ground robots lambda_bad = LAMBDA_BAD; 2G,2A and 2G
#                    aerial_risk   drones d_0.5 x D05_FACTOR, ground robots
#                                  lambda_bad = AERIAL_LAMBDA_BAD; 2G,2A and 2A
#                    both_risk     lambda_bad = LAMBDA_BAD and d_0.5 x D05_FACTOR; 2G,2A
#   fig12          Fig. 12: Het., G,A, one launch per time limit in FIG12_LIMITS,
#                  in fig12/t<limit>/; phase 1 of the search up to FIG12_PHASE1_MAX s
#   team_sweep_s3  Fig. 15: Het., n_G, n_A in 0..SWEEP_MAX
# Every launch: solver time SOLVER_SECONDS, p_min P_MIN, time-budget slack SLACK.
# One log per job in /root/results/<RUN_ID>/jobs/<job>.log and the job list of
# each start in jobs_<date>_<time>.txt.
set -u
dir="$(cd "$(dirname "$0")" && pwd)"

# Worker: runs one job line "<name>|<env assignments>|<run_launch.bash args>"
if [ "${1:-}" = "--job" ]; then
  IFS='|' read -r name envs args <<< "$2"
  for d in $(seq "$DOMAIN_BASE" $((DOMAIN_BASE + JOBS - 1))); do
    exec {fd}> "/tmp/choral_domain_$d.lock"
    if flock -n "$fd"; then
      # PIN_CPUS (optional): one logical CPU per slot; slot i (= domain -
      # DOMAIN_BASE) runs the whole launch on CPU i of the list, so parallel
      # launches never share a core
      pin=""
      if [ -n "${PIN_CPUS:-}" ]; then
        read -r -a cpus <<< "$PIN_CPUS"
        pin="taskset -c ${cpus[$((d - DOMAIN_BASE))]}"
      fi
      echo "=== $(date +%T) start $name (domain $d${pin:+, cpu ${pin##* }})"
      # shellcheck disable=SC2086
      env ROS_DOMAIN_ID="$d" $envs $pin bash "$dir/run_launch.bash" $args > "$LOGS/$name.log" 2>&1
      echo "=== $(date +%T) end   $name (exit $?)"
      flock -u "$fd"
      exit 0
    fi
    exec {fd}>&-
  done
  echo "=== $(date +%T) $name: no free ROS domain" >&2
  exit 1
fi

RUN_ID="${RUN_ID:?set RUN_ID}"
ROOT=/root/results/$RUN_ID
export SOLVER_SECONDS="${SOLVER_SECONDS:-120}" P_MIN="${P_MIN:-0.9}" SLACK="${SLACK:-3.0}"
export JOBS="${JOBS:-$(nproc)}" DOMAIN_BASE="${DOMAIN_BASE:-10}"
export LOGS=$ROOT/jobs
GROUPS_="${RUN_GROUPS:-table2_s30 table2_rep ablation_time final fig12 team_sweep_s3}"
MAPS="${MAPS:-forest orchard park cave}"
LAMBDA_BAD="${LAMBDA_BAD:-5.0}"
D05_FACTOR="${D05_FACTOR:-2}"
AERIAL_LAMBDA_BAD="${AERIAL_LAMBDA_BAD:-0.01}"
FIG12_LIMITS="${FIG12_LIMITS:-1 2 5 10 15 30 60 120 180 240 300 360 480 600 3600}"
FIG12_PHASE1_MAX="${FIG12_PHASE1_MAX:-60}"
SWEEP_MAX="${SWEEP_MAX:-6}"
mkdir -p "$LOGS"
list=$ROOT/jobs_$(date +%Y%m%d_%H%M%S).txt
: > "$list"

# d_0.5 of the drones, x factor: 0.25 m in every map but Cave (0.4 m)
d05() { python3 -c "print(round($2 * $([ "$1" = cave ] && echo 0.4 || echo 0.25), 4))"; }

for g in $GROUPS_; do
  for map in $MAPS; do
    case "$g" in
      table2_s30|table2_rep)
        for n in 2 4; do
          echo "${g}_${map}_$n||$ROOT/$g $map $n" >> "$list"
        done ;;
      ablation_time)
        for n in 2 4; do
          echo "${g}_${map}_$n||$ROOT/$g $map $n budget_mode:=none run_hom:=false cost_scaling_override:=0.0" >> "$list"
        done ;;
      final)
        F=$ROOT/final; d=$(d05 "$map" "$D05_FACTOR")
        {
          echo "final_default_4_$map||$F/default_4/$map $map 4"
          echo "final_ground_risk_4_$map||$F/ground_risk_4/$map $map 4 lambda_bad_trav_override:=$LAMBDA_BAD"
          echo "final_ground_risk_g2a0_$map||$F/ground_risk_g2a0/$map $map g2a0 lambda_bad_trav_override:=$LAMBDA_BAD"
          echo "final_aerial_risk_4_$map||$F/aerial_risk_4/$map $map 4 d_05_collision_override:=$d lambda_bad_trav_override:=$AERIAL_LAMBDA_BAD"
          echo "final_aerial_risk_g0a2_$map||$F/aerial_risk_g0a2/$map $map g0a2 d_05_collision_override:=$d lambda_bad_trav_override:=$AERIAL_LAMBDA_BAD"
          echo "final_both_risk_4_$map||$F/both_risk_4/$map $map 4 lambda_bad_trav_override:=$LAMBDA_BAD d_05_collision_override:=$d"
        } >> "$list" ;;
      fig12)
        for t in $FIG12_LIMITS; do
          echo "fig12_${map}_t$t|SOLVER_SECONDS=$t PHASE1_MAX_SECONDS=$FIG12_PHASE1_MAX|$ROOT/fig12/t$t $map 2 run_hom:=false" >> "$list"
        done ;;
      team_sweep_s3)
        for ng in $(seq 0 "$SWEEP_MAX"); do for na in $(seq 0 "$SWEEP_MAX"); do
          [ $((ng + na)) -eq 0 ] && continue
          echo "sweep_${map}_g${ng}a$na||$ROOT/$g $map g${ng}a$na run_hom:=false" >> "$list"
        done; done ;;
      *) echo "unknown group $g"; exit 1 ;;
    esac
  done
done

echo "=== $(date +%T) $(wc -l < "$list") jobs, $JOBS in parallel, solver $SOLVER_SECONDS s"
tr '\n' '\0' < "$list" | xargs -0 -P "$JOBS" -I{} bash "$dir/run_jobs.bash" --job "{}"
echo "=== $(date +%T) all done"
