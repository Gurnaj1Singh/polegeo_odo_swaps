"""Trajectory panels on satellite imagery: FastReg vs FAST-LIO2, FastReg vs Faster-LIO, and all three, with the
YOLO11n Combination 4 pole detector (cache_comb4/). Every panel is saved as its own figure:

  a  odometry only, whole drive (aligned on the first 20-420 m only, as in scoring)
  b  + snow poles + 10 % GNSS (seed 0), a fixed 400 m stretch centred on the middle of the surveyed pole section
  c  + snow poles + 0 % GNSS, the same stretch

  ../venv/Scripts/python paper_ipas/analysis/fig_traj_lio.py          (from odometry_benchmark/)
  -> paper_ipas/figures/traj_lio/<comparison>_<a|b|c>.pdf|png

Corrected positions come from fig_traj.track() (scripts/04_gnss_sweep.py run() returning positions); its medians
are checked against results/snowpole_all_methods_comb4.csv before plotting. Imagery: Esri World Imagery via
osm_basemap.py (tiles cached in figures/map_cache/, not redistributed); its credit is printed under every panel.
"""
import json
import pickle
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fig_traj as F  # noqa: E402
import osm_basemap  # noqa: E402
import phase2 as P  # noqa: E402

ROOT = P.ROOT
P.sweep.CACHE_DIR = ROOT / "cache_comb4"  # YOLO11n Combination 4 detections (fig_traj sets the signal cache)
OUT = P.FIGS / "traj_lio"
# label, csv key, name in results, colour (reference palette slots 1-3), line style
METHODS = {"FastReg": ("fastreg_run", "FastReg-run", "#2a78d6", "-"),
           "FAST-LIO2": ("fastlio2", "FAST-LIO2", "#eb6834", "--"),
           "Faster-LIO": ("fasterlio", "Faster-LIO", "#1baf7a", "-.")}
COMPARISONS = {"fastreg_vs_fastlio2": ["FastReg", "FAST-LIO2"],
               "fastreg_vs_fasterlio": ["FastReg", "Faster-LIO"],
               "fastreg_vs_fastlio2_vs_fasterlio": ["FastReg", "FAST-LIO2", "Faster-LIO"]}
ZOOM_M, SEED = 400.0, 0
CREDIT = osm_basemap.PROVIDERS["esri_imagery"][1]


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.patheffects as pe
    import matplotlib.pyplot as plt
    OUT.mkdir(parents=True, exist_ok=True)
    det = pickle.load(open(P.sweep.CACHE_DIR / "detections.pkl", "rb"))
    with P.sweep.quiet():
        ref_e, ref_n = P.sweep.reference_track(det)
        gt_n, gt_e, mn_n, mx_n, mn_e, mx_e, *_ = P.gu.load_gnss_data_and_calculate_utm_range(
            str(ROOT / "polegeo" / "groundtruth_poles.csv"))
    poles, bounds = np.c_[gt_e, gt_n], (mn_n, mx_n, mn_e, mx_e)
    pub = pd.read_csv(ROOT / "results" / "snowpole_all_methods_comb4.csv").set_index("method")

    res = {}
    for label, (key, sname, *_) in METHODS.items():
        csv = str(P.csv_of(key))
        r = {}
        for pct in (10, 0):
            pe_, pn_, err, fe, fn = F.track(csv, pct, det, ref_e, ref_n, poles, bounds, SEED)
            med = round(float(np.median(err)), 2)
            assert med == pub.loc[sname, f"gnss{pct}_median_m"], (label, pct, med)
            r[pct] = (pe_, pn_, med)
        n = len(ref_e)  # the CSV has 2 extra GNSS rows; frames index its first len(ref_e) rows, as in run()
        aj = json.loads((ROOT / "outputs" / "csv" / f"incremental_navigation_results_{key}.align.json").read_text())
        res[label] = dict(track=r, fe=fe[:n], fn=fn[:n], drift=aj["raw_vs_gnss_median_m"])
        print(label, "median error 10 % / 0 % GNSS:", r[10][2], "/", r[0][2], "m; raw drift median", aj["raw_vs_gnss_median_m"])

    e0, n0 = ref_e[0], ref_n[0]
    km = lambda e, n: ((np.asarray(e) - e0) / 1000, (np.asarray(n) - n0) / 1000)
    inside = np.where((ref_n >= mn_n) & (ref_n <= mx_n) & (ref_e >= mn_e) & (ref_e <= mx_e))[0]
    trav = np.r_[0, np.cumsum(np.hypot(np.diff(ref_e), np.diff(ref_n)))]
    mid = (trav[inside[0]] + trav[inside[-1]]) / 2
    win = (trav >= mid - ZOOM_M / 2) & (trav <= mid + ZOOM_M / 2)
    ze, zn = ref_e[win], ref_n[win]
    near = (poles[:, 0] > ze.min() - 30) & (poles[:, 0] < ze.max() + 30) & \
           (poles[:, 1] > zn.min() - 30) & (poles[:, 1] < zn.max() + 30)

    plt.rcParams.update({"font.family": "serif", "font.size": 8, "axes.linewidth": 0.6, "axes.edgecolor": "#52514e",
                         "xtick.color": "#52514e", "ytick.color": "#52514e", "pdf.fonttype": 42})
    gt = dict(color="white", lw=2.2, path_effects=[pe.Stroke(linewidth=3.4, foreground="#0b0b0b"), pe.Normal()])
    outline = [pe.Stroke(linewidth=2.6, foreground="#0b0b0b", alpha=0.7), pe.Normal()]

    def finish(fig, ax, zoom, path):
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("East (km from start)")
        ax.set_ylabel("North (km from start)")
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        # legend below the map, so it never covers a trajectory; the credit line goes under it
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), fontsize=6, handlelength=2.4, frameon=False)
        fig.tight_layout(pad=0.4, rect=(0, 0.03, 1, 1))
        fig.canvas.draw()
        ax.set_adjustable("box")
        osm_basemap.add(ax, zoom, origin=(e0, n0), scale=1000.0, provider="esri_imagery", grey=False, alpha=1.0,
                        credit=False)
        fig.text(0.99, 0.005, CREDIT, ha="right", va="bottom", fontsize=4.3, color="#3d3d3a")
        fig.savefig(path.with_suffix(".pdf"))
        fig.savefig(path.with_suffix(".png"), dpi=300)
        plt.close(fig)

    for name, labels in COMPARISONS.items():
        # (a) odometry only, whole drive
        fig, ax = plt.subplots(figsize=(3.45, 4.1))
        ax.plot(*km(ref_e, ref_n), zorder=3, label="GNSS reference", **gt)
        for lab in labels:
            key, sname, c, ls = METHODS[lab]
            r = res[lab]
            ax.plot(*km(r["fe"], r["fn"]), color=c, ls=ls, lw=1.3, zorder=4, path_effects=outline,
                    label=f"{lab} odometry (median drift {r['drift']:.0f} m)")
        ax.plot(*km(e0, n0), "o", color="#0b0b0b", mec="white", ms=4, zorder=5)
        ax.annotate("start", km(e0, n0), xytext=(5, 6), textcoords="offset points", fontsize=7, ha="left",
                    color="white")
        (x0, y0), (x1, y1) = km(ze.min() - 60, zn.min() - 60), km(ze.max() + 60, zn.max() + 60)
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec="white", lw=0.9, zorder=6))
        ax.annotate("zoom", (x1, y0), xytext=(3, -2), textcoords="offset points", fontsize=6.5, va="top", color="white")
        finish(fig, ax, 13, OUT / f"{name}_a")

        # (b) 10 % GNSS and (c) 0 % GNSS on the fixed 400 m stretch
        for part, pct in (("b", 10), ("c", 0)):
            fig, ax = plt.subplots(figsize=(3.45, 3.9))
            ax.plot(*km(ze, zn), zorder=3, label="GNSS reference", **gt)
            for lab in labels:
                key, sname, c, ls = METHODS[lab]
                pe_, pn_, med = res[lab]["track"][pct]
                ax.plot(*km(pe_[win], pn_[win]), color=c, ls=ls, lw=1.3, zorder=4, path_effects=outline,
                        label=f"{lab} + poles + {pct} % GNSS (median error {med:.2f} m)")
            ax.scatter(*km(poles[near, 0], poles[near, 1]), s=12, marker="x", color="white", lw=0.9, zorder=2.5,
                       label="surveyed snow poles",
                       path_effects=[pe.Stroke(linewidth=2.0, foreground="#0b0b0b"), pe.Normal()])
            finish(fig, ax, 17, OUT / f"{name}_{part}")
        print("written", name)

    paper_figure(plt, pe, res, km, e0, n0, ref_e, ref_n, ze, zn, win, poles, near)


def paper_figure(plt, pe, res, km, e0, n0, ref_e, ref_n, ze, zn, win, poles, near):
    """Fig. 2 of the paper: panels (a) and (b) of the three-method comparison side by side, drawn at the final printed
    size (one IEEE column, 3.5 in) so that the text is 7-8 pt in print, like the rest of the manuscript. Medians and
    the imagery credit are in the LaTeX caption. -> figures/traj_lio/fig_traj_paper.pdf|png"""
    labels = COMPARISONS["fastreg_vs_fastlio2_vs_fasterlio"]
    plt.rcParams.update({"font.size": 8, "axes.labelsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7,
                         "xtick.major.size": 2, "ytick.major.size": 2, "xtick.major.pad": 1.5, "ytick.major.pad": 1.5})
    gt = dict(color="white", lw=1.7, path_effects=[pe.Stroke(linewidth=2.7, foreground="#0b0b0b"), pe.Normal()])
    outline = [pe.Stroke(linewidth=2.0, foreground="#0b0b0b", alpha=0.7), pe.Normal()]
    fig, (aa, ab) = plt.subplots(1, 2, figsize=(3.5, 2.75))

    # (a) odometry only, whole drive
    aa.plot(*km(ref_e, ref_n), zorder=3, label="GNSS reference", **gt)
    for lab in labels:
        _, _, c, ls = METHODS[lab]
        aa.plot(*km(res[lab]["fe"], res[lab]["fn"]), color=c, ls=ls, lw=1.0, zorder=4, path_effects=outline, label=lab)
    aa.plot(*km(e0, n0), "o", color="#0b0b0b", mec="white", ms=3, zorder=5)
    aa.annotate("start", km(e0, n0), xytext=(3, 4), textcoords="offset points", fontsize=7, color="white")
    (x0, y0), (x1, y1) = km(ze.min() - 60, zn.min() - 60), km(ze.max() + 60, zn.max() + 60)
    aa.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec="white", lw=0.8, zorder=6))
    aa.annotate("(b)", (x1, y0), xytext=(2, -1), textcoords="offset points", fontsize=7, va="top", color="white")

    # (b) snow poles + 10 % GNSS, the fixed 400 m stretch
    ab.plot(*km(ze, zn), zorder=3, **gt)
    for lab in labels:
        _, _, c, ls = METHODS[lab]
        pe_, pn_, _ = res[lab]["track"][10]
        ab.plot(*km(pe_[win], pn_[win]), color=c, ls=ls, lw=1.0, zorder=4, path_effects=outline)
    ab.scatter(*km(poles[near, 0], poles[near, 1]), s=8, marker="x", color="white", lw=0.7, zorder=2.5,
               label="surveyed snow poles", path_effects=[pe.Stroke(linewidth=1.6, foreground="#0b0b0b"), pe.Normal()])

    for ax, tag in ((aa, "(a)"), (ab, "(b)")):
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("East (km)", labelpad=1)
        ax.set_title(tag, fontsize=8, pad=2)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
    aa.set_ylabel("North (km)", labelpad=1)
    h = aa.get_legend_handles_labels()[0] + ab.get_legend_handles_labels()[0]
    fig.legend(handles=h, loc="lower center", ncol=3, fontsize=7, frameon=False, handlelength=1.8,
               columnspacing=0.7, handletextpad=0.4, borderaxespad=0.1)
    fig.tight_layout(pad=0.3, w_pad=0.6, rect=(0, 0.13, 1, 1))
    fig.canvas.draw()
    for ax, zoom in ((aa, 13), (ab, 17)):
        ax.set_adjustable("box")
        osm_basemap.add(ax, zoom, origin=(e0, n0), scale=1000.0, provider="esri_imagery", grey=False, alpha=1.0,
                        credit=False)
    fig.savefig(OUT / "fig_traj_paper.pdf")
    fig.savefig(OUT / "fig_traj_paper.png", dpi=600)
    plt.close(fig)
    print("written fig_traj_paper")


if __name__ == "__main__":
    main()
