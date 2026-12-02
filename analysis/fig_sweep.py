"""Fig. 15 of the paper: team composition, one heatmap per map over (n_G, n_A) = 0..N.

Usage:
    python fig_sweep.py <run_dir> [--folder team_sweep_s3] [--max 6] [--nc-as-inf] [--no-ground-only]
                        [--width 3.5] [--out fig_sweep.pdf] [--dpi 300]

Input: <run_dir>/<folder>/results_team.csv and results.csv (Het., two
budgets) and one log per launch, log_<map>_g<G>a<A>.txt (run_jobs.bash,
group team_sweep_s3, SWEEP_MAX).

Each cell: mission time [s] (max over robots) and, if any, the number of idle
robots (robots without a route in the plan, from results.csv: distance
< 0.01 m) in red in the top-right corner. Colour: mission time on one
sequential blue ramp, normalized per map (the maps differ by an order of
magnitude); every value is printed, so colour is never the only cue.
Infeasible teams:
    "inf.":  proven, the lower bound on the budgets the team needs exceeds
             its number of robots (log "BUDGET lower bound"), or a task is
             out of reach of every robot;
    "n.c.":  not certified, no route set within the budgets is found within
             the time limit, without a proof of infeasibility ("inf." with
             --nc-as-inf).
Writes the figure (2 x 2 grid, PDF, and PNG at --dpi) and prints the grid
per map, with the worst accident probability P = max(P_trav, P_coll).
"""
import argparse
import csv
import os
import re
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap, Normalize  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

MAPS = [("forest", "Forest"), ("orchard", "Orchard"), ("park", "Park"), ("cave", "Cave")]
# Sequential blue ramp (steps 100-700 of the reference palette)
BLUES = ["#cce3fd", "#9dc8f7", "#6aabf1", "#338ced", "#2370cd", "#1757ac", "#0e3d7e"]
INK, INK_LIGHT = "#1f2328", "#ffffff"
NEUTRAL = "#e6e6e6"
IDLE = "#e0201b"  # idle robots
FS_T, FS_P, FS_AX = 5.2, 4.6, 5.5  # font sizes at print scale [pt]: time, other labels, axes


def team_rows(path):
    rows = {}
    for r in csv.DictReader(open(path)):
        if None in r.values() or None in r or "het" not in r["method"]:
            continue
        rows[(r["map"], int(r["n_ground"]), int(r["n_aerial"]))] = r  # last launch wins
    return rows


def idle_counts(path):
    """(map, n_G, n_A) -> number of idle robots in the last Het. plan."""
    plans = defaultdict(list)
    order = []
    for r in csv.DictReader(open(path)):
        if None in r.values() or None in r or "het" not in r["method"]:
            continue
        key = (r["map"], r["exp_id"])
        if key not in plans:
            order.append(key)
        plans[key].append(r)
    out = {}
    for m, e in order:  # in file order, so the last launch wins
        rs = plans[(m, e)]
        g = sum(1 for r in rs if r["agent_type"] == "GROUND")
        a = sum(1 for r in rs if r["agent_type"] == "AERIAL")
        out[(m, g, a)] = sum(1 for r in rs if float(r["distance"]) < 0.01)
    return out


def cell(d, rows, idle, m, g, a):
    """('ok', time, P, idle) | ('proven',) | ('nc',) | ('missing',)."""
    r = rows.get((m, g, a))
    if r is not None:
        return ("ok", float(r["max_time_s"]),
                max(float(r["max_traversability_prob"]), float(r["max_collision_prob"])),
                idle.get((m, g, a), 0))
    log = os.path.join(d, f"log_{m}_g{g}a{a}.txt")
    if not os.path.exists(log):
        return ("missing",)
    txt = open(log, errors="replace").read()
    lb = re.search(r"needs at least ([\d.e+-]+) time budgets and ([\d.e+-]+) risk budgets \(it has (\d+)\)", txt)
    if lb and (float(lb.group(1)) > int(lb.group(3)) or float(lb.group(2)) > int(lb.group(3))):
        return ("proven",)
    if "Proven infeasible by" in txt:  # some task out of reach of every robot
        return ("proven",)
    if not re.search(r"No solution|_het[a-z_]*\] TEAM", txt):
        return ("missing",)  # launch without a result (crash or timeout)
    return ("nc",)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--folder", default="team_sweep_s3")
    ap.add_argument("--max", type=int, default=6, help="largest number of robots of each type")
    ap.add_argument("--nc-as-inf", action="store_true",
                    help="draw the not-certified cells as infeasible")
    ap.add_argument("--no-ground-only", action="store_true",
                    help="omit the column n_A = 0 (teams of ground robots only)")
    ap.add_argument("--width", type=float, default=3.5, help="figure width [in]")
    ap.add_argument("--out", default="fig_sweep.pdf")
    ap.add_argument("--dpi", type=int, default=300)
    a = ap.parse_args()
    n = a.max + 1

    d = os.path.join(a.run_dir, a.folder)
    rows = team_rows(os.path.join(d, "results_team.csv")) if os.path.exists(os.path.join(d, "results_team.csv")) else {}
    idle = idle_counts(os.path.join(d, "results.csv")) if os.path.exists(os.path.join(d, "results.csv")) else {}

    cmap = LinearSegmentedColormap.from_list("blues", BLUES)
    plt.rcParams["font.sans-serif"] = ["Roboto", "DejaVu Sans"]
    plt.rcParams["font.family"] = "sans-serif"
    fig, axes = plt.subplots(2, 2, figsize=(a.width, a.width * 0.95))
    a0 = 1 if a.no_ground_only else 0  # first column (n_A)
    for i, (ax, (m, name)) in enumerate(zip(axes.ravel(), MAPS)):
        grid = {(g, ae): cell(d, rows, idle, m, g, ae) for g in range(n) for ae in range(n) if g + ae > 0}
        times = [c[1] for c in grid.values() if c[0] == "ok"]
        norm = Normalize(min(times), max(times)) if times else Normalize(0, 1)
        print(f"{name}:")
        for g in range(n):
            line = []
            for ae in range(a0, n):
                x, y = ae - a0, g
                if g + ae == 0:
                    line.append("    --     ")
                    continue
                c = grid[(g, ae)]
                if c[0] == "nc" and a.nc_as_inf:
                    c = ("proven",)
                if c[0] == "ok":
                    v = norm(c[1])
                    ax.add_patch(Rectangle((x, y), 1, 1, facecolor=cmap(v), edgecolor="white", lw=0.8))
                    ink = INK_LIGHT if v > 0.55 else INK
                    ax.text(x + 0.5, y + 0.45, f"{c[1]:.0f}", ha="center", va="center",
                            fontsize=FS_T, color=ink, fontweight="bold")
                    if c[3]:
                        ax.text(x + 0.95, y + 0.95, str(c[3]), ha="right", va="top", fontsize=FS_P,
                                color=IDLE, fontweight="bold")
                    line.append(f"{c[1]:5.0f}/{c[2]:.2f}" + (f"/{c[3]}i" if c[3] else "   "))
                elif c[0] == "proven":
                    ax.add_patch(Rectangle((x, y), 1, 1, facecolor=NEUTRAL, edgecolor="white", lw=0.8))
                    ax.text(x + 0.5, y + 0.5, "inf.", ha="center", va="center", fontsize=FS_P, color=INK)
                    line.append(" infeasible")
                else:
                    ax.add_patch(Rectangle((x, y), 1, 1, facecolor="white", edgecolor=NEUTRAL, lw=1.5,
                                           hatch="////"))
                    ax.text(x + 0.5, y + 0.5, "n.c." if c[0] == "nc" else "--", ha="center", va="center",
                            fontsize=FS_P, color=INK, bbox=dict(facecolor="white", edgecolor="none", pad=0.6))
                    line.append("    n.c.   " if c[0] == "nc" else "  missing  ")
            print("  nG=%d  " % g + " ".join(line))
        ax.set_xlim(0, n - a0)
        ax.set_ylim(0, n)
        ax.set_aspect("auto")
        ax.set_xticks([k + 0.5 for k in range(n - a0)], [str(k) for k in range(a0, n)], fontsize=FS_AX)
        ax.set_yticks([k + 0.5 for k in range(n)], [str(k) for k in range(n)], fontsize=FS_AX)
        ax.tick_params(length=0)
        for s in ax.spines.values():
            s.set_visible(False)
        ax.set_xlabel("Aerial robots $n_A$", fontsize=FS_AX, labelpad=1.5)
        if i % 2 == 0:
            ax.set_ylabel("Ground robots $n_G$", fontsize=FS_AX, labelpad=1.5)
        ax.set_title(name, fontsize=FS_AX + 1, pad=2)
    plt.tight_layout(pad=0.2, w_pad=0.4, h_pad=0.5)
    plt.savefig(a.out)
    png = os.path.splitext(a.out)[0] + ".png"
    plt.savefig(png, dpi=a.dpi)
    print(f"Saved {a.out} and {png}")


if __name__ == "__main__":
    main()
