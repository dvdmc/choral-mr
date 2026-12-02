#!/bin/bash
# Tables and figures of the paper from a run of paper/run_experiments.bash.
# On the host, from the repository root (Python 3 with pandas, matplotlib, seaborn):
#   bash paper/make_outputs.bash results/<RUN_ID>
# Output: results/<RUN_ID>/paper/
#   table2_timings.md   Table 2 (timings, mean ± std per map; LaTeX rows printed)
#   table3.tex          Table 3 (virtual experiments)        tab:virtual_results
#   table3_repeat.tex   Table 3 from the repeat run (response letter)
#   table4.tex          Table 4 (accident rates)             tab:accident_rates
#   relative_gap_vs_time.{pdf,png}   Fig. 12
#   result_virtual.{pdf,png}, accident_park_{ground,aerial}.{pdf,png}   Figs. 13 and 14 (routes)
#   fig_sweep.{pdf,png}              Fig. 15 (team composition)
# Each step is skipped when its experiment is missing.
set -u
RUN="${1:?usage: bash paper/make_outputs.bash results/<RUN_ID>}"
A="$(cd "$(dirname "$0")/.." && pwd)/analysis"
OUT="$RUN/paper"
mkdir -p "$OUT"

if [ -d "$RUN/timings" ]; then
  echo "== Table 2 (timings)"
  python "$A/table_timings.py" "$RUN" | tee "$OUT/table2_timings.md"
fi
if [ -d "$RUN/table2_s30" ] && [ -d "$RUN/ablation_time" ]; then
  echo "== Table 3 (virtual experiments)"
  python "$A/table_virtual.py" "$RUN" --out "$OUT/table3.tex"
fi
if [ -d "$RUN/table2_rep" ]; then
  echo "== Table 3, repeat (letter, Answer 5.6)"
  python "$A/table_virtual.py" "$RUN" --folder table2_rep --out "$OUT/table3_repeat.tex"
fi
if [ -d "$RUN/final" ]; then
  echo "== Table 4 (accident rates)"
  python "$A/table_accident.py" "$RUN" --nc-as-inf --out "$OUT/table4.tex"
fi
if [ -d "$RUN/fig12" ]; then
  echo "== Fig. 12 (relative gap vs solver time)"
  python "$A/fig_convergence.py" "$RUN" --out "$OUT/relative_gap_vs_time.pdf"
fi
if [ -d "$RUN/team_sweep_s3" ]; then
  echo "== Fig. 15 (team composition)"
  python "$A/fig_sweep.py" "$RUN" --nc-as-inf --no-ground-only --out "$OUT/fig_sweep.pdf"
fi
if [ -d "$RUN/final" ]; then
  echo "== Figs. 13 and 14 (routes from the saved plans)"
  python "$A/fig_routes.py" "$RUN" --out "$OUT"
fi
echo "== done: $OUT"
