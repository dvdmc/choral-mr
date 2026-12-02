"""Fig. 12 of the paper: relative gap of the HVRP solution vs the solver time limit.

Usage:
    python fig_convergence.py <run_dir> [--out relative_gap_vs_time.pdf] [--ref 3600] [--plot-max 600]
                              [--ymax 50] [--dpi 1000]

Input: <run_dir>/fig12/t<limit>/ with one launch per map and time limit
(run_jobs.bash, group fig12: G,A team, Het. with two budgets, p_min = 0.9,
s = 3.0). Each folder holds results.csv (one row per robot) and
log_<map>_2.txt.

For every map and limit t, the cost C(t) of the returned plan is the max over
robots of total_cost, the route cost minimized by the min-max objective
(time + alpha * safety, solver units), and the relative gap is
    gap(t) = (C(t) - C(ref)) / C(ref) * 100 %,
with C(ref) the cost at the limit --ref. Each limit is a separate launch, so
a curve may rise between limits. Limits at which no plan satisfies the
budgets are left out (printed as "--").

Outputs: the figure (PDF, and PNG at --dpi) with the limits up to --plot-max,
and on stdout a Markdown table of the gaps plus, for each map, the limit
after which the gap stays below 1 % and 0.1 %. The task count in the legend
is read from the log ("Found N tasks", which includes the depot, as in
Table 2).
"""
import argparse
import csv
import glob
import os
import re

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import pandas as pd  # noqa: E402
import seaborn as sns  # noqa: E402

MAPS = ["forest", "orchard", "park", "cave"]
PLOT_ORDER = ["orchard", "forest", "park", "cave"]  # legend order (and colors)
NAMES = {"forest": "Forest", "orchard": "Orchard", "park": "Park", "cave": "Cave"}


def plan_cost(folder, m):
    """Cost of the Het. plan of map m in folder, or None if there is none."""
    path = os.path.join(folder, "results.csv")
    if not os.path.exists(path):
        return None
    rows = [r for r in csv.DictReader(open(path))
            if None not in r.values() and r["map"] == m and "het" in r["method"]]
    if not rows:
        return None
    last = rows[-1]["exp_id"]  # last launch of this map in the folder
    rows = [r for r in rows if r["exp_id"] == last]
    return max(float(r["total_cost"]) for r in rows)


def num_tasks(folder, m):
    log = os.path.join(folder, f"log_{m}_2.txt")
    if os.path.exists(log):
        found = re.search(r"Found (\d+) tasks", open(log, errors="replace").read())
        if found:
            return int(found.group(1))
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--out", default="relative_gap_vs_time.pdf")
    ap.add_argument("--ref", type=int, default=3600, help="limit of the reference solution [s]")
    ap.add_argument("--plot-max", type=int, default=600, help="largest limit shown [s]")
    ap.add_argument("--ymax", type=float, default=50, help="top of the y axis (room for the legend)")
    ap.add_argument("--dpi", type=int, default=1000, help="PNG resolution")
    args = ap.parse_args()

    folders = {int(re.search(r"t(\d+)$", d).group(1)): d
               for d in glob.glob(os.path.join(args.run_dir, "fig12", "t*")) if re.search(r"t(\d+)$", d)}
    limits = sorted(folders)
    if args.ref not in limits:
        raise SystemExit(f"No fig12/t{args.ref} folder in {args.run_dir}")

    data, tasks = {}, {}
    for m in MAPS:
        costs = {t: plan_cost(folders[t], m) for t in limits}
        ref = costs[args.ref]
        if ref is None:
            print(f"{m}: no plan at the reference, skipped")
            continue
        tasks[m] = num_tasks(folders[limits[-1]], m)
        data[m] = {}
        for t in limits:
            c = costs[t]
            data[m][t] = None if c is None else (c - ref) / ref * 100.0

    shown = [t for t in limits if t <= args.plot_max]

    # Table of gaps [%]
    print(f"Relative gap [%] of the cost with respect to the solution at {args.ref} s")
    print("| Map (tasks) | " + " | ".join(f"{t} s" for t in shown) + " | < 1 % from | < 0.1 % from |")
    print("|---|" + "---|" * (len(shown) + 2))
    for m, g in data.items():
        def settled(th):
            ok = [t for t in shown if g[t] is not None and all(
                g[u] is not None and abs(g[u]) < th for u in shown if u >= t)]
            return f"{min(ok)} s" if ok else "--"
        cells = ["--" if g[t] is None else f"{g[t]:.1f}" for t in shown]
        print(f"| {NAMES[m]} ({tasks[m]}) | " + " | ".join(cells) + f" | {settled(1.0)} | {settled(0.1)} |")

    # Figure
    plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
    plt.rcParams["font.family"] = "sans-serif"
    sns.set_theme(style="whitegrid", rc={"font.sans-serif": ["DejaVu Sans"]})
    plt.figure(figsize=(6, 2.5))
    rows = [{"vrp_time": t, "relative_gap": g[t], "series": f"{NAMES[m]} ({tasks[m]})"}
            for m in PLOT_ORDER if m in data for g in [data[m]] for t in shown if g[t] is not None]
    # Colors: seaborn "deep" in PLOT_ORDER, fixed so that the figure does not
    # depend on the seaborn version
    deep = ["#4C72B0", "#DD8452", "#55A868", "#C44E52"]
    hue_order = [f"{NAMES[m]} ({tasks[m]})" for m in PLOT_ORDER if m in data]
    palette = {s: deep[PLOT_ORDER.index(m)] for s, m in zip(hue_order, [m for m in PLOT_ORDER if m in data])}
    sns.lineplot(data=pd.DataFrame(rows), x="vrp_time", y="relative_gap", hue="series", marker="o",
                 hue_order=hue_order, palette=palette)
    plt.xlabel("VRP Solver Time (s)")
    plt.ylabel("Rel. Gap (%)")
    plt.legend(title="Map (#Tasks)", loc="upper right", ncol=1)
    plt.ylim(top=args.ymax)
    plt.tight_layout()
    plt.savefig(args.out)
    png = os.path.splitext(args.out)[0] + ".png"
    plt.savefig(png, dpi=args.dpi)
    print(f"Saved {args.out} and {png}")


if __name__ == "__main__":
    main()
