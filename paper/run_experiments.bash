#!/bin/bash
# Every virtual experiment of the paper, inside the container.
# From the repository root on the host (the container does not mount paper/):
#   docker exec -i choral_system env RUN_ID=<id> [JOBS=n] [ALL_CORES=1] [PARTS="..."] bash -s < paper/run_experiments.bash
# (see paper/README.md)
#
# Parts (all by default):
#   timings  Table 2 (PRM, distance and cost matrices): one launch at a time,
#            RUNS (default 5) per map, nothing else running
#   tables   Table 3 (Hom., Het. (vel.), Het.; G,A and 2G,2A) with a repeat
#            run, and Table 4 (accident rates)
#   fig12    Fig. 12, solver-time study (G,A, Het.), limits 1..600 s and the
#            3600 s reference (FIG12_LIMITS); phase 1 of the search lasts at
#            most 60 s, so the limits above 120 s extend phase 2
#   sweep    Fig. 15, team composition n_G, n_A in 0..6 (Het.)
# Settings of the paper (defaults of run_jobs.bash): solver time 120 s (every
# map), p_min = 0.9, s = 3.0. Table 4: ground risk lambda_bad = 5 /m; aerial
# risk d_0.5 x 2 with safer ground robots (lambda_bad = 0.01 /m); both risks
# lambda_bad = 5 /m and d_0.5 x 2.
#
# The solver is time-limited, so its result depends on the CPU time it gets:
# run nothing else meanwhile (see the CPU pinning below).
# Output: /root/results/<RUN_ID>/ (then paper/make_outputs.bash on the host).
set -u
RUN_ID="${RUN_ID:?set RUN_ID, e.g. RUN_ID=paper_$(date +%Y%m%d)}"
export RUN_ID

# CPU pinning: the solver (OR-Tools routing) is single-threaded, so the cores
# are used by running one launch per physical core, each pinned to its own
# core (no two launches share a core or its hyper-thread sibling). On hybrid
# CPUs (e.g. Intel P- and E-cores) only the fastest cores are used, so every
# launch gets the same CPU speed; ALL_CORES=1 uses every physical core.
# JOBS (default: all selected cores) takes the first JOBS of them.
cores=$(lscpu -p=CPU,CORE,SOCKET,MAXMHZ | grep -v '^#' | awk -F, '!seen[$3","$2]++ {print $1, ($4 == "" ? 0 : $4)}')
fmax=$(echo "$cores" | awk '$2 > m {m = $2} END {print m + 0}')
if [ "${ALL_CORES:-0}" = 1 ] || [ "$fmax" = 0 ]; then
  PIN_CPUS=$(echo "$cores" | awk '{printf "%s ", $1}')
else
  PIN_CPUS=$(echo "$cores" | awk -v f="$fmax" '$2 >= 0.95 * f {printf "%s ", $1}')
fi
read -r -a pin_list <<< "$PIN_CPUS"
JOBS="${JOBS:-${#pin_list[@]}}"
[ "$JOBS" -gt "${#pin_list[@]}" ] && JOBS=${#pin_list[@]}
PIN_CPUS="${pin_list[*]:0:$JOBS}"
PARTS="${PARTS:-timings tables fig12 sweep}"
S=/root/choral_ws/src/mr_het_coord/mr_het_coord_ros/scripts
OUT=/root/results/$RUN_ID
mkdir -p "$OUT"
log="$OUT/run_experiments.log"
{
  echo "=== $(date '+%F %T') start RUN_ID=$RUN_ID JOBS=$JOBS PARTS='$PARTS'"
  echo "host: $(hostname), $(nproc) CPUs, $(lscpu | sed -n 's/^Model name: *//p')"
  git -C /root/choral_ws/src/mr_het_coord log -1 --format='code: %h %s' 2>/dev/null || true
} | tee -a "$log"

# Copy of the drivers used, next to the results
mkdir -p "$OUT/drivers" && cp "$S"/run_jobs.bash "$S"/run_launch.bash "$S"/run_timings.bash "$OUT/drivers/"

has() { [[ " $PARTS " == *" $1 "* ]]; }

if has timings; then
  echo "=== $(date +%T) timings (Table 2), one launch at a time" | tee -a "$log"
  RUN_ID=$RUN_ID RUNS="${RUNS:-5}" bash "$S/run_timings.bash" >> "$log" 2>&1
fi

groups=""
has tables && groups="$groups table2_s30 table2_rep ablation_time final"
has fig12 && groups="$groups fig12"
has sweep && groups="$groups team_sweep_s3"
if [ -n "$groups" ]; then
  echo "=== $(date +%T) groups:$groups ($JOBS in parallel, pinned to CPUs $PIN_CPUS)" | tee -a "$log"
  RUN_GROUPS="$groups" JOBS="$JOBS" PIN_CPUS="$PIN_CPUS" bash "$S/run_jobs.bash" >> "$log" 2>&1
fi
echo "=== $(date '+%F %T') done. Next, on the host: bash paper/make_outputs.bash results/$RUN_ID" | tee -a "$log"
