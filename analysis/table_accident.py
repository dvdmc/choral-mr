"""Table 4 of the paper: our method under higher accident rates, per map.

Usage:
    python table_accident.py <run_dir> [--folder final] [--default-from table2_s30]
                             [--nc-as-inf] [--out table4.tex]

Input: <run_dir>/<folder>/<scenario>_<team>/<map>/ with results_team.csv and
the launch log, one launch per folder (run_jobs.bash, group final).
Scenarios (column "Param.": the parameters changed from the default; lambda_trav of the ground robots on
difficult terrain [1/m], d_0.5 of the aerial robots [m]; Cave: d_0.5 x 1.6):
    default        0.05, 0.25          2G,2A (row taken from Table 3, --default-from)
    ground_risk    5,    0.25          2G,2A and 2G
    aerial_risk    0.01, 0.5           2G,2A and 2A
    both_risk      5,    0.5           2G,2A
Cells: mission time T [s] and worst accident probability P = max(P_trav,
P_coll) of our method (Het., two budgets). Without a route set within the
budgets: "inf." when the lower bound on the budgets exceeds the number of
robots or a task is out of reach of every robot, "n.c." (not certified)
otherwise; --nc-as-inf reports both as "inf.". Writes the LaTeX table (LF
line ends) and prints the values.
"""
import argparse
import csv
import os
import re

MAPS = [("forest", "Forest"), ("orchard", "Orchard"), ("park", "Park"), ("cave", "Cave")]


def param(*changed):
    """Cell of the "Param." column, one changed parameter per line."""
    return r"\begin{tabular}[c]{@{}l@{}}" + r"\\ ".join(changed) + r"\end{tabular}"


LAM5, LAM001 = r"$\lambda_{\text{trav}}{=}5$", r"$\lambda_{\text{trav}}{=}0.01$"
# (folder, changed parameters for the "Param." column, team)
CASES = [("default_4", "Default", "2G, 2A"),
         ("ground_risk_4", param(LAM5, r"$d_{0.5}{=}0.25$"), "2G, 2A"),
         ("ground_risk_g2a0", param(LAM5, r"$d_{0.5}{=}0.25$"), "2G"),
         ("aerial_risk_4", param(LAM001, r"$d_{0.5}{=}0.5$"), "2G, 2A"),
         ("aerial_risk_g0a2", param(LAM001, r"$d_{0.5}{=}0.5$"), "2A"),
         ("both_risk_4", param(LAM5, r"$d_{0.5}{=}0.5$"), "2G, 2A")]
LB = re.compile(r"needs at least ([\d.e+-]+) time budgets and ([\d.e+-]+) risk budgets \(it has (\d+)\)")


def het_outcome(run, folder, case, m, default_from):
    """('ok', T, P) | ('proven',) | ('nc',) | ('missing',) for our method."""
    d = os.path.join(run, folder, case, m)
    p = os.path.join(d, "results_team.csv")
    if case == "default_4" and default_from:
        p = os.path.join(run, default_from, "results_team.csv")  # same launch as Table 3
    row = None
    if os.path.exists(p):
        for r in csv.DictReader(open(p)):
            if None in r.values() or None in r or r["method"].endswith("_hom"):
                continue
            if case == "default_4" and default_from and (
                    r["map"] != m or (r["n_ground"], r["n_aerial"]) != ("2", "2")):
                continue
            row = r
    if row is not None:
        return ("ok", float(row["max_time_s"]),
                max(float(row["max_traversability_prob"]), float(row["max_collision_prob"])))
    logs = [f for f in os.listdir(d) if f.startswith("log_")] if os.path.isdir(d) else []
    txt = open(os.path.join(d, logs[0]), errors="replace").read() if logs else ""
    lb = LB.search(txt)
    if lb and (float(lb.group(1)) > int(lb.group(3)) or float(lb.group(2)) > int(lb.group(3))):
        return ("proven",)
    if "Proven infeasible by" in txt:  # some task out of reach of every robot
        return ("proven",)
    return ("nc",) if "No solution" in txt else ("missing",)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--folder", default="final")
    ap.add_argument("--nc-as-inf", action="store_true", help="report the not-certified launches as infeasible")
    ap.add_argument("--default-from", default="table2_s30")
    ap.add_argument("--out", default="table4.tex")
    a = ap.parse_args()

    body = []
    for case, prm, team in CASES:
        cells, plain = [], []
        for m, _ in MAPS:
            c = het_outcome(a.run_dir, a.folder, case, m, a.default_from)
            if c[0] == "nc" and a.nc_as_inf:
                c = ("proven",)
            if c[0] == "ok":
                cells.append(f"{c[1]:.0f} & {c[2]:.2f}")
                plain.append(f"{c[1]:6.0f}  {c[2]:.2f}")
            else:
                label = {"proven": "inf.", "nc": "n.c.", "missing": "--"}[c[0]]
                cells.append(rf"\multicolumn{{2}}{{c}}{{{label}}}")
                plain.append(f"{label:>11}")
        body.append((case.rsplit("_", 1)[0], prm, team, " & ".join(cells)))
        print(f"{case:18} {team:7} " + " ".join(plain))

    # One block per scenario (midrule between them), its parameters merged over its teams
    lines, k = [], 0
    while k < len(body):
        grp = [r for r in body[k:] if r[0] == body[k][0]]
        if k:
            lines.append(r"\midrule")
        for j, (_, prm, team, cells) in enumerate(grp):
            first = ""
            if j == 0:
                first = rf"\multirow{{{len(grp)}}}{{*}}{{{prm}}}" if len(grp) > 1 else prm
            lines.append(f"{first} & {team} & {cells} " + r"\\")
        k += len(grp)
    head = " & ".join(rf"\multicolumn{{2}}{{c}}{{{name}}}" for _, name in MAPS)
    rules = " ".join(rf"\cmidrule(lr){{{3 + 2 * i}-{4 + 2 * i}}}" for i in range(len(MAPS)))
    sub = " & ".join(r"T [s] & $P$" for _ in MAPS)
    tex = r"""\begin{table}[!t]
\color{blue} % Revision: new table
\centering
\caption{\changes{Mission time $T$ and worst-case accident probability $P$ of our method under different accident rates. Default: the rates of \reftab{tab:virtual_results}, $\lambda_{\text{trav}} = \SI{0.05}{\per\meter}$ on difficult terrain for the ground robots and $d_{0.5} = \SI{0.25}{\meter}$ for the aerial robots ($\SI{0.4}{\meter}$ in the Cave). Param.: the parameters changed with respect to the default, $\lambda_{\text{trav}}$ in $\si{\per\meter}$ and $d_{0.5}$ in $\si{\meter}$ ($0.5$ and $\SI{0.8}{\meter}$ in the Cave). inf.: OR-Tools does not find a route set within the budgets of the team.""" + ("" if a.nc_as_inf else " n.c.: no route set satisfying the budgets is found within the solver time.") + r"""}}
\label{tab:accident_rates}
\setlength{\tabcolsep}{2pt}
\resizebox{\columnwidth}{!}{%
\begin{tabular}{@{}ll""" + "cc" * len(MAPS) + r"""@{}}
\toprule
Param. & Team & """ + head + r""" \\
""" + rules + r"""
 & & """ + sub + r""" \\
\midrule
""" + "\n".join(lines) + r"""
\bottomrule
\end{tabular}%
}
\end{table}
"""
    open(a.out, "w", newline="\n").write(tex)
    print(f"Saved {a.out}")


if __name__ == "__main__":
    main()
