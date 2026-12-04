# Virtual experiments of the paper (run of 2026-12-02)

Raw results behind Tables 2–4 and Figs. 12–15 of the paper, produced with `paper/run_experiments.bash` and summarised with `paper/make_outputs.bash` (see `paper/README.md`).

- Computer: AMD Ryzen 9 7950X (16 cores), Docker container of `docker_gs`, 16 launches in parallel, each pinned to its own physical core.
- Settings: solver time 120 s, p_min = 0.9, time-budget slack s = 3.0, two-phase budget search.
- The Fig. 12 reference (`fig12/t3600`) ran afterwards on 4 cores with the same settings as the other limits (phase 1 up to 60 s).
- The run was named `paper_main2`; the paths inside the logs and `config_*.json` files keep that name.

| Folder | Paper item | Content |
|---|---|---|
| `timings/` | Table 2 | 5 runs per map, `TIMING` lines of each log |
| `table2_s30/` | Table 3 | Hom. and Het., G,A and 2G,2A |
| `table2_rep/` | Table 3 (repeat) | same launches, run-to-run variation |
| `ablation_time/` | Table 3, Het. (vel.) | time costs only, no budgets |
| `final/<scenario>_<team>/<map>/` | Table 4, Figs. 13–14 | accident-rate scenarios and their plans |
| `fig12/t<limit>/` | Fig. 12 | G,A, Het., one launch per solver time limit |
| `team_sweep_s3/` | Fig. 15 | Het., n_G, n_A in 0..6 |
| `paper/` | | outputs of `make_outputs.bash` |
| `jobs/`, `jobs_*.txt`, `run_experiments.log` | | scheduler logs |

Each launch folder holds `results.csv` (per robot), `results_team.csv` (team worst case), the plans `plan_hom.json` and `plan_het_two.json` (Het. only when a route set within the budgets was found), the resolved parameters `config_<map>_<agents>agents_<id>.json` and the console log `log_<map>_<agents>.txt`.
