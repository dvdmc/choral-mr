"""Figs. 13 and 14 of the paper: routes drawn from the saved plans.

Fig. 13: Hom. (top) and Het. (bottom) for the four maps, 2G,2A, default rates
         (result_virtual.{png,pdf}).
Fig. 14: Het. in the Park under the ground and the aerial risk, one image each
         (accident_park_{ground,aerial}.{png,pdf}).

Usage:
    python fig_routes.py <run_dir> [--maps <dir with <map>.pgm>] [--out <dir>] [--lw 1.6] [--dpi 600]

Input: <run_dir>/final/<scenario>/<map>/plan_{hom,het_two}.json (run_jobs.bash, group final;
one polyline per robot, in metres; vehicle order A, A, G, G) and the map images <map>.pgm
(0 obstacle, 125 difficult terrain, 200 task, 255 free; resolution from RES).
World to pixel: col = x / res, row = H - 1 - y / res. Output: --out (default <run_dir>/paper).
"""
import argparse
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from PIL import Image  # noqa: E402

RES = {"forest": 0.0333, "orchard": 0.025, "park": 0.1, "cave": 0.3}
NAMES = {"forest": "Forest", "orchard": "Orchard", "park": "Park", "cave": "Cave"}
ORDER = ["forest", "orchard", "park", "cave"]
FS = 13  # font size of Fig. 13 [pt] (the figure is scaled to the text width)
# task dot diameter relative to the line width (the Cave has many tasks close together)
DOT = {"forest": 1.1, "orchard": 1.1, "park": 1.0, "cave": 0.55}
# vehicle order A, A, G, G
COLORS = ["#FF0000", "#0033FF", "#00CC00", "#FF00FF"]
FREE, DIFFICULT, OBSTACLE, TASK = (1, 1, 1), (80 / 255, 70 / 255, 30 / 255), (0, 0, 0), "#F5A623"  # difficult terrain: brown of Fig. 11


def load_map(maps_dir, m):
    a = np.array(Image.open(os.path.join(maps_dir, f"{m}.pgm")))
    rgb = np.ones(a.shape + (3,))
    rgb[a == 0] = OBSTACLE
    rgb[a == 125] = DIFFICULT
    r = RES[m]
    h, w = a.shape
    ys, xs = np.where(a == 200)
    tasks = np.c_[xs * r, (h - 1 - ys) * r]
    inside = np.where(a > 0)  # free, difficult, tasks
    pad = 1.0
    box = (inside[1].min() * r - pad, (inside[1].max() + 1) * r + pad,
           (h - 1 - inside[0].max()) * r - pad, (h - inside[0].min()) * r + pad)
    return rgb, (0, w * r, 0, h * r), tasks, box


def draw(ax, rgb, extent, tasks, box, plan, lw, dot=1.0):
    ax.imshow(rgb, extent=extent, interpolation="nearest")
    for k in range(plan.get("num_vehicles", 4)):
        pts = np.array(plan[f"agent{k + 1}"])
        if len(pts) > 1:
            ax.plot(pts[:, 0], pts[:, 1], color=COLORS[k % 4], lw=lw, solid_joinstyle="round",
                    solid_capstyle="round")
    ax.scatter(tasks[:, 0], tasks[:, 1], s=(lw * dot) ** 2, c=TASK, zorder=3, linewidths=0)
    ax.set_xlim(box[0], box[1])
    ax.set_ylim(box[2], box[3])
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(False)


def plan_of(run, scenario, m, het):
    return json.load(open(os.path.join(run, "final", scenario, m,
                                       "plan_het_two.json" if het else "plan_hom.json")))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--maps", default=os.path.join(os.path.dirname(__file__), "..", "choral_ws", "src",
                                                     "mr_het_coord", "maps"))
    ap.add_argument("--out", default=None)
    ap.add_argument("--lw", type=float, default=1.6, help="route line width [pt]")
    ap.add_argument("--dpi", type=int, default=600)
    a = ap.parse_args()
    out = a.out or os.path.join(a.run_dir, "paper")
    os.makedirs(out, exist_ok=True)
    plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
    plt.rcParams["font.family"] = "sans-serif"
    maps = {m: load_map(a.maps, m) for m in ORDER}

    # Fig. 13: 2 x 4, panels of the same height, widths from the aspect of each map
    ratios = [(maps[m][3][1] - maps[m][3][0]) / (maps[m][3][3] - maps[m][3][2]) for m in ORDER]
    panel_h = 1.55
    fig = plt.figure(figsize=(panel_h * sum(ratios) + 2.3, 2 * panel_h + 0.5))
    gs = fig.add_gridspec(2, 5, width_ratios=ratios + [0.85], left=0.05, right=0.995, top=0.995,
                          bottom=0.1, wspace=0.03, hspace=0.03)
    for i, het in enumerate([False, True]):
        for j, m in enumerate(ORDER):
            ax = fig.add_subplot(gs[i, j])
            draw(ax, *maps[m], plan_of(a.run_dir, "default_4", m, het), a.lw, DOT[m])
            if j == 0:
                ax.set_ylabel("Heterogeneous" if het else "Homogeneous", fontsize=FS,
                              fontweight="bold" if het else "normal")
            if i == 1:
                ax.set_xlabel(NAMES[m], fontsize=FS)
    lax = fig.add_subplot(gs[:, 4])
    lax.axis("off")
    handles = [Line2D([], [], color=c, lw=a.lw * 1.5) for c in COLORS]
    lax.legend(handles, ["Aerial", "robots", "Ground", "robots"], loc="center left", frameon=False,
               fontsize=FS - 1, handlelength=1.6, borderaxespad=0)
    path = os.path.join(out, "result_virtual.png")
    fig.savefig(path, dpi=a.dpi)
    fig.savefig(os.path.splitext(path)[0] + ".pdf")
    plt.close(fig)
    print("Saved", path)

    # Fig. 14: Park, Het., ground and aerial risk, one image each
    m = "park"
    w = (maps[m][3][1] - maps[m][3][0]) / (maps[m][3][3] - maps[m][3][2])
    for scen, name in [("ground_risk_4", "accident_park_ground"), ("aerial_risk_4", "accident_park_aerial")]:
        fig = plt.figure(figsize=(1.7 * w, 1.7))
        ax = fig.add_axes([0, 0, 1, 1])
        draw(ax, *maps[m], plan_of(a.run_dir, scen, m, True), a.lw, DOT[m])
        path = os.path.join(out, name + ".png")
        fig.savefig(path, dpi=a.dpi)
        fig.savefig(os.path.splitext(path)[0] + ".pdf")
        plt.close(fig)
        print("Saved", path)


if __name__ == "__main__":
    main()
