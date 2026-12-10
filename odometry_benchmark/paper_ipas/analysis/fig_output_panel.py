"""Output panel of the hand-drawn pipeline figure (Fig. 1), in a simple style: cross-track offset from the GNSS reference
versus distance along the road, for FastReg, FAST-LIO2 and Faster-LIO at 10 % GNSS (seed 0, YOLO11n Combination 4).

The 300 m stretch is chosen automatically inside the surveyed pole section, among the representative ones (each
method's median within x1.5 of its whole-section median, LIO systems in the paper's order): the one where FastReg's
median error is largest relative to the worse of the two LIO systems. The legend gives the medians over the WHOLE pole section (the
paper's numbers), not over the stretch; the stretch medians are printed and written to the README.

  ../venv/Scripts/python paper_ipas/analysis/fig_output_panel.py          (from odometry_benchmark/)
  -> paper_ipas/figures/pipeline_assets/output_panel{,_nolegend}.png, output_panel_legend.png, diagram_legend.png
"""
import pickle
import random
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fig_pipeline as FP  # noqa: E402
import fig_traj as F  # noqa: E402
import phase2 as P  # noqa: E402

ROOT, C = FP.ROOT, FP.C
P.sweep.CACHE_DIR = ROOT / "cache_comb4"
OUT = P.FIGS / "pipeline_assets"
DPI, HALF, STEP, PCT, SEED = 600, 150.0, 10.0, 10, 0
TYPICAL = 1.5  # a stretch counts as representative if each method's median is within x1.5 of its section median
LIO_P90 = 3.0  # m; and both LIO systems' 90th-percentile error in the stretch stays below this
# label, csv key, name in results, colour, line style, line width
METHODS = (("FastReg", "fastreg_run", "FastReg-run", C["lidar"], "-", 1.0),
           ("FAST-LIO2", "fastlio2", "FAST-LIO2", "#e8a33d", "--", 1.1),
           ("Faster-LIO", "fasterlio", "Faster-LIO", "#d1342f", "-", 1.4))


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    OUT.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.family": "serif", "font.size": 8, "mathtext.fontset": "cm", "axes.linewidth": 0.7})

    det = pickle.load(open(P.sweep.CACHE_DIR / "detections.pkl", "rb"))
    with P.sweep.quiet():
        ref_e, ref_n = P.sweep.reference_track(det)
        gt_n, gt_e, mn_n, mx_n, mn_e, mx_e, *_ = P.gu.load_gnss_data_and_calculate_utm_range(
            str(ROOT / "polegeo" / "groundtruth_poles.csv"))
    poles, bounds = np.c_[gt_e, gt_n], (mn_n, mx_n, mn_e, mx_e)
    pub = pd.read_csv(ROOT / "results" / "snowpole_all_methods_comb4.csv").set_index("method")

    tracks = {}
    for lab, key, sname, *_ in METHODS:
        pe_, pn_, err, *_ = F.track(str(P.csv_of(key)), PCT, det, ref_e, ref_n, poles, bounds, SEED)
        med = round(float(np.median(err)), 2)
        assert med == pub.loc[sname, f"gnss{PCT}_median_m"], (lab, med)
        tracks[lab] = (pe_, pn_, med, np.hypot(pe_ - ref_e, pn_ - ref_n))

    # the 300 m stretch, fully inside the pole section, where FastReg is worst relative to both LIO systems
    trav = np.r_[0, np.cumsum(np.hypot(np.diff(ref_e), np.diff(ref_n)))]
    inside = np.where((ref_n >= mn_n) & (ref_n <= mx_n) & (ref_e >= mn_e) & (ref_e <= mx_e))[0]
    lo, hi = trav[inside[0]] + HALF, trav[inside[-1]] - HALF
    # representative, not extreme: every method's stretch median within a factor TYPICAL of its whole-section
    # median, and the LIO systems in the paper's order (Faster-LIO <= FAST-LIO2 <= FastReg)
    best = None
    for c in np.arange(lo, hi, STEP):
        w = np.abs(trav - c) <= HALF
        m = {lab: float(np.median(tracks[lab][3][w])) for lab, *_ in METHODS}
        typical = all(1 / TYPICAL <= m[lab] / tracks[lab][2] <= TYPICAL for lab, *_ in METHODS)
        if not typical or not m["Faster-LIO"] <= m["FAST-LIO2"] <= m["FastReg"]:
            continue
        # no shared excursion: the LIO systems stay near the reference over (almost) the whole stretch
        if max(np.percentile(tracks[lab][3][w], 90) for lab in ("FAST-LIO2", "Faster-LIO")) > LIO_P90:
            continue
        score = m["FastReg"] / max(m["FAST-LIO2"], m["Faster-LIO"])
        if best is None or score > best[0]:
            best = (score, c, m)
    score, centre, wmed = best
    frame = int(np.argmin(np.abs(trav - centre)))
    print(f"stretch {centre - HALF:.0f}-{centre + HALF:.0f} m of travel (frame {frame}); stretch medians",
          {k: round(v, 2) for k, v in wmed.items()}, f"ratio {score:.2f}")

    w = np.abs(trav - trav[frame]) <= HALF
    gt = np.c_[ref_e[w], ref_n[w]]
    along = trav[w] - trav[frame]
    random.seed(SEED)  # the same draws as track(): one per frame from frame 1 on
    fixes = np.array([i for i in range(1, len(ref_e)) if random.uniform(0, 100) < PCT])
    fixes = fixes[w[fixes]]
    near = np.hypot(poles[:, 0] - ref_e[frame], poles[:, 1] - ref_n[frame]) < HALF + 20

    handles = [Line2D([], [], color=C["ink"], lw=1.8, label="GNSS reference")]
    handles += [Line2D([], [], color=col, ls=ls, lw=lw, label=f"{lab} ({tracks[lab][2]:.2f} m)")
                for lab, _, _, col, ls, lw in METHODS]
    handles += [Line2D([], [], color=C["gnss"], marker="o", ls="", ms=4, label=f"GNSS fix ({PCT}%)"),
                Line2D([], [], color=C["pole"], marker="x", ls="", ms=4, mew=1.1, label="surveyed poles")]
    # reading order in two columns: reference, FastReg, FAST-LIO2 | Faster-LIO, GNSS fix, poles
    order = [0, 1, 2, 3, 4, 5]

    def panel(with_legend):
        fig, o = plt.subplots(figsize=(2.6, 3.7 if with_legend else 3.3))
        o.axvline(0, color=C["ink"], lw=1.8, zorder=2)
        for lab, _, _, col, ls, lw in METHODS:
            x_, y_ = FP.road_coords(np.c_[tracks[lab][0][w], tracks[lab][1][w]], gt, along)
            o.plot(x_, y_, color=col, ls=ls, lw=lw, zorder=3 if lab != "FastReg" else 2.5)
        o.scatter(np.zeros(len(fixes)), trav[fixes] - trav[frame], s=16, color=C["gnss"], zorder=5)
        o.scatter(*FP.road_coords(poles[near], gt, along), s=16, marker="x", color=C["pole"], lw=1.0, zorder=1)
        o.set_ylim(-HALF, HALF)
        xs = np.concatenate([FP.road_coords(np.c_[tracks[lab][0][w], tracks[lab][1][w]], gt, along)[0]
                             for lab, *_ in METHODS] + [FP.road_coords(poles[near], gt, along)[0]])
        o.set_xlim(min(-2.0, np.nanmin(xs) - 0.8), max(2.0, np.nanmax(xs) + 0.8))
        o.grid(True, ls=":", lw=0.5, color="#b8b8b8")
        o.tick_params(labelsize=7)
        o.set_xlabel("Cross-track offset from GNSS ref. (m)", fontsize=8)
        o.set_ylabel("Along-road distance (m)", fontsize=8)
        if with_legend:
            o.legend(handles=[handles[i] for i in order], loc="lower center", bbox_to_anchor=(0.5, 1.01), ncol=2,
                     fontsize=6.5, frameon=True, framealpha=1, edgecolor="#cccccc", handlelength=1.8,
                     columnspacing=0.8, borderpad=0.4, handletextpad=0.5)
        fig.savefig(OUT / f"output_panel{'' if with_legend else '_nolegend'}.png", dpi=DPI, bbox_inches="tight",
                    pad_inches=0.03, transparent=True)
        plt.close(fig)

    panel(True)
    panel(False)

    def legend_png(name, hs, ncol, size):
        fig = plt.figure(figsize=size)
        fig.legend(handles=hs, loc="center", ncol=ncol, fontsize=7, frameon=False, handlelength=1.8,
                   columnspacing=1.0)
        fig.savefig(OUT / f"{name}.png", dpi=DPI, bbox_inches="tight", pad_inches=0.03, transparent=True)
        plt.close(fig)

    legend_png("output_panel_legend", handles, 2, (2.6, 0.7))
    # legend for the rest of the diagram: colour meanings only (the trajectory entries live with the output panel)
    diagram = [Line2D([], [], color=C["lidar"], lw=2, label="LiDAR data"),
               Line2D([], [], color=C["imu"], lw=2, label="IMU data"),
               Line2D([], [], color=C["gnss"], lw=2, label="GNSS"),
               Line2D([], [], color=C["pole"], lw=2, label="snow poles"),
               Patch(fc=C["box_lidar"], ec=C["lidar"], label="LiDAR-only odometry"),
               Patch(fc=C["box_lio"], ec=C["imu"], label="LiDAR-inertial odometry"),
               Patch(fc=C["box_fixed"], ec=C["muted"], label="unchanged stage"),
               Line2D([], [], color=C["imu"], lw=1.2, ls=(0, (2, 2)), label="IMU used once (levelling)"),
               Line2D([], [], color=C["pole"], marker="o", mfc="none", ls="", ms=6, mew=1.3, label="detected pole")]
    legend_png("diagram_legend", diagram, 1, (1.9, 2.2))

    (OUT / "README_output_panel.txt").write_text(
        "Made by analysis/fig_output_panel.py, 600 dpi, transparent background.\n"
        f"10 % GNSS, seed 0, YOLO11n Combination 4. Stretch: {centre - HALF:.0f}-{centre + HALF:.0f} m of travel "
        f"(centre frame {frame}), chosen among the representative 300 m stretches of the pole section (each "
        "method's median within x1.5 of its section median) as the one with the largest ratio of FastReg's median "
        "error to the worse LIO system's.\n"
        f"Legend medians = whole pole section: " + ", ".join(f"{lab} {tracks[lab][2]:.2f} m" for lab, *_ in METHODS)
        + ".\nStretch medians: " + ", ".join(f"{k} {v:.2f} m" for k, v in wmed.items()) + ".\n"
        "Colours: FastReg " + C["lidar"] + ", FAST-LIO2 #e8a33d (dashed), Faster-LIO #d1342f, GNSS reference "
        + C["ink"] + ", GNSS fix " + C["gnss"] + ", surveyed poles " + C["pole"] + ".\n", encoding="utf-8")
    print("written output_panel.png, output_panel_nolegend.png, output_panel_legend.png, diagram_legend.png")


if __name__ == "__main__":
    main()
