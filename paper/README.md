# Reproducing the virtual experiments of the paper

These scripts run every virtual experiment of the paper and generate its tables and figures. The results of the paper are in `results/paper_20261202/` (see its README), so the tables can be generated without running the experiments (step 3).

| Paper item | Experiment (`PARTS`) | Output of `make_outputs.bash` |
|---|---|---|
| Table 2: map parameters and timings | `timings` | `table2_timings.md` |
| Table 3: virtual experiments | `tables` | `table3.tex` (plus `table3_repeat.tex`, a repeat run for the run-to-run variation) |
| Table 4: accident rates | `tables` | `table4.tex` |
| Fig. 12: relative gap vs solver time | `fig12` | `relative_gap_vs_time.{pdf,png}` |
| Fig. 13 and Fig. 14: routes in RViz | `tables` (saved plans) | captured by hand, see the last section |
| Fig. 15: team composition | `sweep` | `fig_sweep.{pdf,png}` |

Settings:
- Solver time 120 s for every map, p_min = 0.9, time-budget slack s = 3.0.
- Two-phase budget search; for Fig. 12, phase 1 lasts at most 60 s.
- Table 4 scenarios:
  - ground risk: λ_bad = 5 /m
  - aerial risk: drones d_0.5 × 2, ground λ_bad = 0.01 /m
  - both risks: λ_bad = 5 /m and d_0.5 × 2

## 1. Container
From the repository root, on Linux with Docker:
```bash
docker compose build          # once
docker compose up -d          # starts the container choral_system
docker exec choral_system bash -c "source /opt/ros/jazzy/setup.bash && source /root/aerostack2_ws/install/setup.bash && export LD_LIBRARY_PATH=/opt/or-tools/lib:\$LD_LIBRARY_PATH && cd /root/choral_ws && colcon build --packages-select mr_het_coord mr_het_coord_ros"
```

## 2. Experiments
The script is passed to the container through stdin, because the container does not mount `paper/`:
```bash
docker exec -i choral_system env RUN_ID=paper_$(date +%Y%m%d) bash -s < paper/run_experiments.bash
```
- **Cores:** the OR-Tools routing search is single-threaded, so the script uses the cores by running one launch per physical core.
  - Each launch is pinned with `taskset` to its own core. No two launches share a core or its hyper-thread sibling, which is what degrades a time-limited search.
  - On hybrid CPUs (Intel P- and E-cores), only the fastest cores are used, so every launch gets the same CPU speed. `ALL_CORES=1` uses every physical core.
  - `JOBS=n` limits the number of launches in parallel.
  - The chosen CPUs are written to the log. Run nothing else meanwhile.
- **`PARTS`** selects the experiments; the default is all of them:
  - `timings`: about 15 min, one launch at a time.
  - `tables`: 48 launches.
  - `fig12`: 56 launches of 1–600 s and 4 launches of 3600 s (the reference).
  - `sweep`: 192 launches.
  - The total time divides by the number of cores used: roughly 18 h of launches in total (4 h of them for the Fig. 12 reference), about 2 h on 16 cores.
  - Example: `env RUN_ID=... PARTS="tables fig12" ...`.
- **Restarting:** a stopped run can be started again with the same `RUN_ID`, preferably with `PARTS` limited to the unfinished parts. The launches that already finished are skipped.
- **Output:** `results/<RUN_ID>/`, with the log in `run_experiments.log` (it records the CPU and the code commit) and a copy of the drivers used.
- **Scripts** (in `choral_ws/src/mr_het_coord/mr_het_coord_ros/scripts/`):
  - `run_jobs.bash` builds the list of launches and runs them in parallel, one ROS domain each.
  - `run_launch.bash` runs one launch.
  - `run_timings.bash` runs the Table 2 timings.
  - The output folder names of the groups are fixed by the stored results: `table2_s30` and `table2_rep` (Table 3), `ablation_time` (Het. (vel.) in Table 3), `final` (Table 4), `fig12`, `team_sweep_s3` (Fig. 15).

## 3. Tables and figures
On the host (Python 3 with pandas, matplotlib, seaborn):
```bash
bash paper/make_outputs.bash results/<RUN_ID>          # e.g. results/paper_20261202
```
The outputs go to `results/<RUN_ID>/paper/`.

Launches without a route set within the budgets are reported as **inf.**: OR-Tools does not find a route set within the budgets of the team in the solver time (`--nc-as-inf`). Run `table_accident.py` or `fig_sweep.py` without that flag to see which of them the planner's own checks also show to be infeasible (the team needs more budgets than it has robots, or a task is out of reach of every robot).

## 4. Fig. 13 and Fig. 14 (RViz)
`show_plan.bash` shows a saved plan without solving again.

Terminal A, inside the container:
```bash
source /opt/ros/jazzy/setup.bash
rviz2 -d /root/choral_ws/src/mr_het_coord/mr_het_coord_ros/config/rviz.rviz
```
- Fixed frame: `earth`.
- Map display Alpha: 1.0. At the saved 0.7, the obstacles look dark grey.
- Display "CHORAL planning": `tasks` and `hetPath` on, `PRM` off.
- Turn off the camera and point-cloud displays; there is no data for them.
- Use the same camera view for all panels: set it once and save it with File → Save Config As.
- Each replay takes a few seconds to start, because it builds the map and the PRM before publishing.
- A replayed Hom. plan also appears under the `hetPath` namespace.
- With tmux (installed in the image), one shell is enough: run `tmux new -s viz`, then split it with `Ctrl+b %`.

Terminal B, inside the container, one plan at a time (Ctrl+C before the next one):
```bash
S=/root/choral_ws/src/mr_het_coord/mr_het_coord_ros/scripts/show_plan.bash
R=/root/results/<RUN_ID>/final

# Fig. 13: 4 maps x (Hom. top, Het. bottom), 2G,2A, default rates
bash $S forest  $R/default_4/forest/plan_hom.json
bash $S forest  $R/default_4/forest/plan_het_two.json
bash $S orchard $R/default_4/orchard/plan_hom.json
bash $S orchard $R/default_4/orchard/plan_het_two.json
bash $S park    $R/default_4/park/plan_hom.json
bash $S park    $R/default_4/park/plan_het_two.json
bash $S cave    $R/default_4/cave/plan_hom.json
bash $S cave    $R/default_4/cave/plan_het_two.json

# Fig. 14: Park, 2G,2A, Het. with the increased risks of Table 4
bash $S park $R/ground_risk_4/park/plan_het_two.json   # ground risk
bash $S park $R/aerial_risk_4/park/plan_het_two.json   # aerial risk (safer ground robots)
```

Path colours (vehicle order A, A, G, G): red = aerial 1, blue = aerial 2, green = ground 1, yellow = ground 2.

To display from the container, start it with access to the X server:
- Linux: run `xhost +local:root` before `docker compose up`.
- Windows (Docker Desktop with WSLg), in PowerShell from the repository root:
  ```powershell
  docker run -d --name choral_viz -e DISPLAY=:0 -v /run/desktop/mnt/host/wslg/.X11-unix:/tmp/.X11-unix -v "${PWD}/choral_ws:/root/choral_ws" -v "${PWD}/results:/root/results" choral_system tail -f /dev/null
  docker exec -it choral_viz bash
  ```
  Then build the workspace once inside the container (step 1).

## Timings (Table 2)
Each launch logs `TIMING` lines in milliseconds:
- `prm_ms`: the whole PRM construction (graph from the task positions, connected components, RRT* connection of disconnected tasks).
- `dist_ms`: A* between all task pairs (distance matrix and paths).
- `het_cost_ms` + `hazard_ms`: the heterogeneous costs. The accident rate is integrated once per path, direction of travel and robot type, sampled at the map resolution; the safety-cost and hazard matrices share it.
