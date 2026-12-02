"""Table 2 of the paper: time to build the PRM and the distance and cost matrices.

Usage: python table_timings.py <run_dir>

Reads the TIMING lines of <run_dir>/timings/<map>_run<i>/log.txt
(run_timings.bash): prm_ms, dist_ms, het_cost_ms and hazard_ms. The
heterogeneous costs of Table 2 are het_cost_ms + hazard_ms (safety-cost and
hazard matrices, both integrated per direction of travel). Prints mean and
standard deviation over the runs (sample std, as numpy.std(ddof=1)), in ms,
as a Markdown table and as LaTeX rows for Table 2.
"""
import glob
import os
import re
import statistics
import sys

MAPS = [("orchard", "Orchard"), ("forest", "Forest"), ("park", "Park"), ("cave", "Cave")]  # order of Table 2
KEYS = ["prm_ms", "dist_ms", "het_cost_ms", "hazard_ms"]


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    run = sys.argv[1]
    print("| Map | tasks | runs | PRM [ms] | distances [ms] | het. costs [ms] (cost + hazard) |")
    print("|---|---|---|---|---|---|")
    tex = []
    for m, name in MAPS:
        vals = {k: [] for k in KEYS}
        tasks = None
        for log in sorted(glob.glob(os.path.join(run, "timings", f"{m}_run*", "log.txt"))):
            txt = open(log, errors="replace").read()
            got = {k: re.findall(rf"TIMING {k} ([0-9.]+)", txt) for k in KEYS}
            if not all(got.values()):
                print(f"  incomplete: {log}")
                continue
            for k in KEYS:
                vals[k].append(float(got[k][0]))
            t = re.search(r"TIMING prm_ms [0-9.]+ \((\d+) tasks", txt)
            tasks = int(t.group(1)) if t else tasks
        n = len(vals["prm_ms"])
        if n == 0:
            print(f"| {name} | -- | 0 | | | |")
            continue
        het = [a + b for a, b in zip(vals["het_cost_ms"], vals["hazard_ms"])]

        def ms(v):
            sd = statistics.stdev(v) if len(v) > 1 else 0.0
            return statistics.mean(v), sd
        p, d, h = ms(vals["prm_ms"]), ms(vals["dist_ms"]), ms(het)
        print(f"| {name} | {tasks} | {n} | {p[0]:.1f} ± {p[1]:.1f} | {d[0]:.1f} ± {d[1]:.1f} | {h[0]:.1f} ± {h[1]:.1f} |")
        tex.append(f"{name} & ... & {tasks} & ${p[0]:.1f}\\pm{p[1]:.1f}$ & ${d[0]:.1f}\\pm{d[1]:.1f}$ & ${h[0]:.1f}\\pm{h[1]:.1f}$ \\\\")
    print("\nLaTeX rows (size column left as in the paper):")
    print("\n".join(tex))


if __name__ == "__main__":
    main()
