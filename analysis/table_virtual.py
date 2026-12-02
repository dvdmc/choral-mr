"""Table 3 of the paper: results of the virtual experiments.

Usage:
    python table_virtual.py <run_dir> [--folder table2_s30] [--ablation ablation_time] [--out table3.tex]

Input (one launch per map and team, run_jobs.bash, groups table2_s30 or
table2_rep, and ablation_time):
    <run_dir>/<folder>/results_team.csv    Hom. and Het. (two budgets)
    <run_dir>/<ablation>/results_team.csv  Het. (vel.): time costs only (alpha = 0), no budgets
The last row per (map, team, method) is used; malformed rows are skipped.

Rows: map x team (G,A; 2G,2A) x method (Hom., Het. (vel.), Het.).
Columns, team worst case:
    distance [m], time [s], P_trav, P_coll                       (lower is better)
    difficult-terrain distance of the ground robots [m]          (lower)
    min. and mean clearance of the aerial robots [m]             (higher)
    distance of the aerial robots closer than 2 d_0.5 [m]        (lower)
In each (map, team) block the best value of each column is bold (ties too).
Writes the LaTeX table (table* environment, LF line ends) to --out and prints
the values.
"""
import argparse
import csv
import os

MAPS = [("forest", "Forest"), ("orchard", "Orchard"), ("park", "Park"), ("cave", "Cave")]
TEAMS = [((1, 1), "G, A"), ((2, 2), "2G, 2A")]
METHODS = [("hom", "Hom."),
           ("time", r"Het.\ (vel.)"),
           ("het", r"\textbf{Het. (ours)}")]
# (csv column, decimals, lower is better)
COLS = [("max_distance_m", 0, True), ("max_time_s", 0, True),
        ("max_traversability_prob", 2, True), ("max_collision_prob", 2, True),
        ("max_difficult_terrain_dist_m", 1, True), ("min_min_clearance_m", 2, False),
        ("min_mean_clearance_m", 2, False), ("max_close_dist_th2_m", 1, True)]


def read(path, method_of):
    rows = {}
    if not os.path.exists(path):
        raise SystemExit(f"missing {path}")
    for r in csv.DictReader(open(path)):
        if None in r.values() or None in r:
            continue
        m = method_of(r["method"])
        rows[(r["map"], int(r["n_ground"]), int(r["n_aerial"]), m)] = r
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--folder", default="table2_s30", help="Hom. and Het. launches (table2_rep: repeat run)")
    ap.add_argument("--ablation", default="ablation_time")
    ap.add_argument("--out", default="table3.tex")
    a = ap.parse_args()

    rows = read(os.path.join(a.run_dir, a.folder, "results_team.csv"),
                lambda m: "hom" if m.endswith("_hom") else "het")
    rows.update(read(os.path.join(a.run_dir, a.ablation, "results_team.csv"), lambda m: "time"))

    body, plain = [], []
    for mi, (m, mname) in enumerate(MAPS):
        for ti, ((g, ae), tname) in enumerate(TEAMS):
            vals = {}
            for meth, _ in METHODS:
                r = rows.get((m, g, ae, meth))
                if r is None:
                    raise SystemExit(f"missing result: {m} {g}G{ae}A {meth}")
                vals[meth] = [round(float(r[c]), d) for c, d, _ in COLS]
            best = []
            for j, (_, _, low) in enumerate(COLS):
                col = [vals[meth][j] for meth, _ in METHODS]
                best.append(min(col) if low else max(col))
            for k, (meth, label) in enumerate(METHODS):
                cells = []
                for j, (_, d, _) in enumerate(COLS):
                    v = vals[meth][j]
                    s = f"{v:.{d}f}"
                    cells.append(rf"\textbf{{{s}}}" if v == best[j] else s)
                # Map name turned 90 degrees, centred on its six rows
                map_cell = (rf"\multirow{{6}}{{*}}{{\rotatebox[origin=c]{{90}}{{{mname}}}}}"
                            if ti == 0 and k == 0 else "")
                team_cell = rf"\multirow{{3}}{{*}}{{{tname}}}" if k == 0 else ""
                body.append(f"{map_cell} & {team_cell} & {label} & " + " & ".join(cells) + r" \\")
                plain.append(f"{mname:8} {tname:7} {meth:5} " + " ".join(f"{vals[meth][j]:8}" for j in range(len(COLS))))
            if ti == 0:
                body.append(r"\cmidrule{2-11}")
        if mi < len(MAPS) - 1:
            body.append(r"\midrule")

    tex = r"""\begin{table*}[!t]
\color{blue} % Revision: new table
\centering
\caption{Results for the virtual experiments using different Ground (G) and Aerial (A) robot team compositions. Worst-case (maximum) team performance is reported. \textbf{Homogeneous (Hom.)} is the standard method used in the literature for multi-robot routing and coordination~\changes{\cite{david2022sweep, zhou2023racer, hardouin2023centdec, xu2025efficient}}\changes{, which treats all robots as identical and uses distance as the only cost}. \textbf{Heterogeneous (Het.)} corresponds to our proposed planning\changes{, with platform-specific time and safety costs. Het.\ (vel.) only considers the velocity of each platform, i.e., the platform-specific time costs without the safety costs. The last four columns only depend on the geometry of the routes and on the map: the distance travelled by the ground robots over difficult terrain, and the minimum clearance, the mean clearance, and the distance travelled closer than $2d_{0.5}$ to obstacles by the aerial robots. The best value of each team is shown in bold}.}
\label{tab:virtual_results}
\setlength{\tabcolsep}{4pt}
\resizebox{\textwidth}{!}{%
\begin{tabular}{@{}lllcccccccc@{}}
\toprule
 & & & \multicolumn{4}{c}{Efficiency and accident probability} & \multicolumn{4}{c}{\changes{Route geometry}} \\
\cmidrule(lr){4-7} \cmidrule(l){8-11}
Map & Team & Method & Distance [m] $\downarrow$ & Time [s] $\downarrow$ & \begin{tabular}[c]{@{}c@{}}Trav. acc.\\ prob. $\downarrow$\end{tabular} & \begin{tabular}[c]{@{}c@{}}Coll. acc.\\ prob. $\downarrow$\end{tabular} & \begin{tabular}[c]{@{}c@{}}\changes{G difficult}\\ \changes{terrain [m]} $\downarrow$\end{tabular} & \begin{tabular}[c]{@{}c@{}}\changes{A min.}\\ \changes{clearance [m]} $\uparrow$\end{tabular} & \begin{tabular}[c]{@{}c@{}}\changes{A mean}\\ \changes{clearance [m]} $\uparrow$\end{tabular} & \begin{tabular}[c]{@{}c@{}}\changes{A dist.}\\ \changes{$<2d_{0.5}$ [m]} $\downarrow$\end{tabular} \\
\midrule
""" + "\n".join(body) + r"""
\bottomrule
\end{tabular}
}
\end{table*}
"""
    open(a.out, "w", newline="\n").write(tex)  # LF, as in the paper repository
    print("map      team    meth  " + " ".join(f"{c[:8]:>8}" for c, _, _ in COLS))
    print("\n".join(plain))
    print(f"Saved {a.out}")


if __name__ == "__main__":
    main()
