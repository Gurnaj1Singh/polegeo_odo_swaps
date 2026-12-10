"""Draft pipeline figure (Fig. 1) drawn from the data: one LiDAR scan and the IMU stream from the SnowPole bag, a
SnowPole Detection test image (Combination 4) with YOLO11n detections, and the corrected trajectories of the pipeline.

  ../venv/Scripts/python paper_ipas/analysis/fig_pipeline.py          (from odometry_benchmark/)
  -> paper_ipas/figures/fig_pipeline.pdf|png

Frame choice: the first SnowPole Detection *test* image (results/detector_dataset_frame_map.csv; dataset images are
byte-identical to bag frames) in the middle third of the surveyed section with a cached YOLO11n detection inside the 5 m
correction gate. The output panel shows a 200 m stretch around that frame as a road strip: distance along the GNSS
reference (vertical) and signed offset from it (horizontal, exaggerated), at 10 % GNSS (seed 0).
Colours encode the modality: blue = LiDAR, orange = IMU, violet = GNSS, green = snow poles; box fills mark learned
LiDAR-only odometry (blue), LiDAR-inertial odometry (orange) and the unchanged localization (grey).
Equation numbers refer to main_review.tex: (1) IMU propagation, (2) alignment, (3) dead reckoning, (4) pole correction.
"""
import pickle
import random
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fig_traj as F  # noqa: E402
import phase2 as P  # noqa: E402

ROOT = P.ROOT
P.sweep.CACHE_DIR = ROOT / "cache_comb4"
DATASET = ROOT.parent / ("SnowPole Detection A Comprehensive Dataset for Detection and Localization Using LiDAR Imaging "
                         "in Nordic Winter Conditions") / "SnowPole_Detection_Dataset" / "combined_color"
C = {"lidar": "#2a78d6", "imu": "#eb6834", "gnss": "#6250d6", "pole": "#008300", "ink": "#0b0b0b", "muted": "#52514e",
     "box_lidar": "#dbe8f8", "box_lio": "#fde4d6", "box_fixed": "#ecebe7"}
HALF = 100.0  # m of road on either side of the chosen frame in the output strip


def pick_frame(det, ref_e, ref_n, bounds):
    fm = pd.read_csv(ROOT / "results" / "detector_dataset_frame_map.csv")
    mn_n, mx_n, mn_e, mx_e = bounds
    inside = np.where((ref_n >= mn_n) & (ref_n <= mx_n) & (ref_e >= mn_e) & (ref_e <= mx_e))[0]
    lo, hi = np.percentile(inside, [33, 66])
    for _, r in fm[fm.split == "test"].sort_values("frame").iterrows():
        f = int(r.frame)
        if lo <= f <= hi and any(d <= 5 for _, d, _ in det["frames"][f]):
            return f, r.image
    raise SystemExit("no suitable test frame")


def road_coords(q, gt, along):
    """Signed offset from, and distance along, the reference polyline gt (N x 2) for points q (M x 2)."""
    tang = np.gradient(gt, axis=0)
    tang /= np.linalg.norm(tang, axis=1, keepdims=True)
    i = np.argmin(((q[:, None, :] - gt[None, :, :]) ** 2).sum(-1), axis=1)
    d = q - gt[i]
    return tang[i, 0] * d[:, 1] * -1 + tang[i, 1] * d[:, 0], along[i] + (tang[i] * d).sum(1)  # (right +, along)


def main():
    import cv2
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Patch
    from ultralytics import YOLO

    det = pickle.load(open(P.sweep.CACHE_DIR / "detections.pkl", "rb"))
    with P.sweep.quiet():
        ref_e, ref_n = P.sweep.reference_track(det)
        gt_n, gt_e, mn_n, mx_n, mn_e, mx_e, *_ = P.gu.load_gnss_data_and_calculate_utm_range(
            str(ROOT / "polegeo" / "groundtruth_poles.csv"))
    poles, bounds = np.c_[gt_e, gt_n], (mn_n, mx_n, mn_e, mx_e)
    frame, image = pick_frame(det, ref_e, ref_n, bounds)
    print("frame", frame, "image", image)

    # --- inputs from the data --------------------------------------------------------------------------------------
    stamps = pd.read_csv(ROOT / "cache" / "scan_stamps.csv")
    idx = int(stamps.idx[np.argmin(np.abs(stamps.record_time - det["timestamps_range"][frame]))])
    pts = np.load(ROOT / "cache" / "scans" / f"{idx:06d}.npy")
    inten = np.load(ROOT / "cache" / "scans_intensity" / f"{idx:06d}.npy").astype(float)
    t_scan = float(stamps.sensor_stamp[stamps.idx == idx].iloc[0])
    imu = np.load(ROOT / "paper_ipas" / "data" / "imu.npz")
    win = (imu["t"] > t_scan - 3) & (imu["t"] < t_scan + 3)

    bgr = cv2.imread(str(DATASET / "test" / image), cv2.IMREAD_COLOR)  # uint8 = raw16 >> 8, as in training
    model = YOLO(str(ROOT / "models" / "yolo11n_comb4_final.pt"))
    pad = cv2.copyMakeBorder(bgr, 16, 16, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))
    res = model.predict(pad, imgsz=1024, conf=0.6, iou=0.7, max_det=300, verbose=False)[0]
    boxes = res.boxes.xyxy.cpu().numpy()
    boxes[:, [1, 3]] -= 16
    confs = res.boxes.conf.cpu().numpy()
    cx = float(boxes[np.argmax(confs), [0, 2]].mean()) if len(boxes) else 512.0
    x0 = int(np.clip(cx - 192, 0, 1024 - 384))
    crop = cv2.cvtColor(bgr[:, x0:x0 + 384], cv2.COLOR_BGR2RGB)

    # --- output: corrected trajectories (10 % GNSS) as a road strip around the frame --------------------------------
    trav = np.r_[0, np.cumsum(np.hypot(np.diff(ref_e), np.diff(ref_n)))]
    w = np.abs(trav - trav[frame]) <= HALF
    gt = np.c_[ref_e[w], ref_n[w]]
    along = trav[w] - trav[frame]
    strip = {}
    for lab, key in (("FastReg", "fastreg_run"), ("FAST-LIO2", "fastlio2")):
        pe_, pn_, err, *_ = F.track(str(P.csv_of(key)), 10, det, ref_e, ref_n, poles, bounds, 0)
        strip[lab] = (*road_coords(np.c_[pe_[w], pn_[w]], gt, along), round(float(np.median(err)), 2))
    random.seed(0)
    fixes = np.array([i for i in range(1, len(ref_e)) if random.uniform(0, 100) < 10])  # draws of 04_gnss_sweep.run
    fixes = fixes[w[fixes]]
    near = np.hypot(poles[:, 0] - ref_e[frame], poles[:, 1] - ref_n[frame]) < HALF + 20
    pole_xy = road_coords(poles[near], gt, along)

    # --- figure ----------------------------------------------------------------------------------------------------
    plt.rcParams.update({"font.family": "serif", "font.size": 7, "axes.linewidth": 0.5, "mathtext.fontset": "cm",
                         "pdf.fonttype": 42})
    fig = plt.figure(figsize=(7.16, 3.35))
    cv = fig.add_axes([0, 0, 1, 1]); cv.set_xlim(0, 1); cv.set_ylim(0, 1); cv.axis("off")

    def box(x, y, w_, h, fc, title, lines=(), ec=C["muted"]):
        cv.add_patch(FancyBboxPatch((x, y), w_, h, boxstyle="round,pad=0.004,rounding_size=0.012", fc=fc, ec=ec, lw=0.8))
        cv.text(x + w_ / 2, y + h - 0.02, title, ha="center", va="top", fontsize=7, weight="bold", color=C["ink"])
        for i, s in enumerate(lines):
            cv.text(x + w_ / 2, y + h - 0.07 - i * 0.045, s, ha="center", va="top", fontsize=6.1, color=C["ink"])

    def arrow(a, b, color=C["ink"], ls="-", lw=0.9, rad=0.0):
        cv.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=7, color=color, lw=lw, ls=ls,
                                     connectionstyle=f"arc3,rad={rad}", shrinkA=1, shrinkB=1))

    def header(x, s):
        cv.text(x, 0.985, s, ha="left", va="top", fontsize=7.4, weight="bold", color=C["muted"])

    header(0.012, "Inputs")
    header(0.262, "Odometry (replaced)")
    header(0.482, "Localization (unchanged)")
    header(0.712, "Output")

    def frame_axes(ax, color):
        ax.set_xticks([]); ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_color(color); sp.set_linewidth(1.0)

    # LiDAR scan, bird's-eye view, with the detected poles circled
    a = fig.add_axes([0.02, 0.6, 0.2, 0.3])
    m = (np.abs(pts[:, 0]) < 35) & (np.abs(pts[:, 1]) < 22)
    vmax = np.percentile(inten[m], 97)
    a.scatter(pts[m, 0], pts[m, 1], c=inten[m], cmap="Blues", vmin=-0.4 * vmax, vmax=vmax, s=0.25, lw=0,
              rasterized=True)
    for c_, d_, _ in det["frames"][frame]:
        a.scatter(c_[0], c_[1], s=30, facecolors="none", edgecolors=C["pole"], lw=1.1)
    a.plot(0, 0, marker=(3, 0, -90), color=C["ink"], ms=5)
    a.set_xlim(-35, 35); a.set_ylim(-22, 22); a.set_aspect("equal")
    frame_axes(a, C["lidar"])
    a.set_title(r"LiDAR scan $\mathbf{p}^L_j$, 10 Hz (top view)", fontsize=6.3, pad=2, color=C["lidar"])

    # IMU
    t = imu["t"][win] - t_scan
    for k, (sig, lab) in enumerate(((np.degrees(imu["gyro"][win, 2]), r"$\omega_{m,z}$ (°/s)"),
                                     (imu["acc"][win, 0], r"$a_{m,x}$ (m/s$^2$)"))):
        b = fig.add_axes([0.02, 0.43 - k * 0.075, 0.2, 0.06])
        b.plot(t, sig, color=C["imu"], lw=0.45)
        b.set_xlim(-3, 3); b.set_yticks([])
        b.set_xticks([-3, 0, 3] if k else []); b.tick_params(labelsize=5, length=1.5, pad=1)
        b.text(0.01, 0.97, lab, transform=b.transAxes, ha="left", va="top", fontsize=5.5,
               bbox=dict(fc="white", ec="none", pad=0.3, alpha=0.85))
        for sp in b.spines.values():
            sp.set_color(C["imu"]); sp.set_linewidth(0.9)
    cv.text(0.12, 0.505, r"built-in IMU $(\omega_m, a_m)$, 100 Hz", ha="center", fontsize=6.3, color=C["imu"])
    cv.text(0.12, 0.248, "time around the scan (s)", ha="center", fontsize=5.3, color=C["muted"])

    # Combination 4 image with YOLO11n detections
    c4 = fig.add_axes([0.02, 0.07, 0.2, 0.135])
    c4.imshow(crop, aspect="auto")
    for (bx0, by0, bx1, by1), cf in zip(boxes, confs):
        if bx1 > x0 and bx0 < x0 + 384:
            c4.add_patch(plt.Rectangle((bx0 - x0, by0), bx1 - bx0, by1 - by0, fill=False, ec="#39ff6a", lw=1.1))
            c4.text(bx1 - x0 + 3, by0, f"pole {cf:.2f}", color=C["pole"], fontsize=5.3, va="top",
                    bbox=dict(fc="white", ec="none", pad=0.4, alpha=0.85))
    frame_axes(c4, C["lidar"])
    c4.set_title("LiDAR image, Combination 4", fontsize=6.3, pad=2, color=C["lidar"])

    # odometry boxes
    box(0.258, 0.64, 0.195, 0.22, C["box_lidar"], "LiDAR only: FastReg",
        ["learned correspondences", "+ RANSAC (GPU)", "IMU: gravity levelling once"], ec=C["lidar"])
    box(0.258, 0.33, 0.195, 0.24, C["box_lio"], "LiDAR + IMU",
        ["FAST-LIO2 / Faster-LIO", "iterated ESKF (CPU)", r"propagation Eq. (1)",
         r"$\mathbf{R},\mathbf{p},\mathbf{v},\mathbf{b}_\omega,\mathbf{b}_a,\mathbf{g}$"], ec=C["imu"])
    cv.text(0.355, 0.27, r"aligned by Eq. (2), step $(\psi_k, d_k)$", ha="center", fontsize=6.1, color=C["ink"])
    cv.text(0.355, 0.225, r"stage time $T_\mathrm{odo}$", ha="center", fontsize=6.1, color=C["muted"], style="italic")

    # localization boxes
    cv.text(0.583, 0.925, r"sparse GNSS $\mathbf{g}_k$, used if $u_k < p$", ha="center", fontsize=6.2, color=C["gnss"])
    box(0.48, 0.66, 0.205, 0.2, C["box_fixed"], "Dead reckoning, Eq. (3)",
        [r"$\hat{\mathbf{x}}_k = \mathcal{F}(\hat{\mathbf{x}}_{k-1}, \psi_k, d_k)$", r"or $\hat{\mathbf{x}}_k = \mathbf{g}_k$"])
    box(0.48, 0.37, 0.205, 0.21, C["box_fixed"], "Pole correction, Eq. (4)",
        [r"nearest surveyed pole $\mathbf{P}_{m^*}$", r"$\hat{\mathbf{x}}_k \leftarrow \mathcal{F}(\mathbf{P}_{m^*}, \cdot\,, r_j)$",
         r"stage time $T_\mathrm{veh}$"])
    box(0.56, 0.07, 0.125, 0.19, C["box_fixed"], "YOLO11n",
        [r"$(r_j, \beta_j)$, $r_j \leq 5$ m", r"stage time $T_\mathrm{pole}$"])
    cv.text(0.515, 0.25, "surveyed\npoles $\\mathbf{P}_m$\n$s$ = 9.2 m", ha="center", va="center", fontsize=5.9,
            color=C["pole"])

    # arrows
    arrow((0.222, 0.76), (0.258, 0.76), C["lidar"])
    arrow((0.222, 0.70), (0.258, 0.47), C["lidar"])
    arrow((0.222, 0.40), (0.258, 0.43), C["imu"], lw=1.2)
    arrow((0.222, 0.45), (0.258, 0.68), C["imu"], ls=(0, (2, 2)), lw=0.8)
    arrow((0.453, 0.76), (0.48, 0.76))
    arrow((0.453, 0.45), (0.48, 0.71))
    arrow((0.583, 0.905), (0.583, 0.862), C["gnss"])
    arrow((0.583, 0.66), (0.583, 0.582))
    arrow((0.622, 0.262), (0.622, 0.37), C["pole"])
    arrow((0.515, 0.305), (0.515, 0.37), C["pole"])
    arrow((0.222, 0.14), (0.56, 0.16), C["lidar"])
    arrow((0.685, 0.475), (0.725, 0.475))
    cv.text(0.705, 0.49, r"$\hat{\mathbf{x}}_k$", ha="center", fontsize=6.5)

    # output: road strip
    o = fig.add_axes([0.725, 0.12, 0.1, 0.78])
    o.axvline(0, color=C["ink"], lw=2.0, zorder=2)
    for lab, col, ls in (("FastReg", C["lidar"], "-"), ("FAST-LIO2", C["imu"], "--")):
        x_, y_, med = strip[lab]
        o.plot(x_, y_, color=col, ls=ls, lw=1.0, zorder=3)
    o.scatter(np.zeros(len(fixes)), trav[fixes] - trav[frame], s=10, color=C["gnss"], zorder=4)
    o.scatter(*pole_xy, s=10, marker="x", color=C["pole"], lw=0.8, zorder=1)
    o.set_xlim(-7, 7); o.set_ylim(-HALF, HALF)
    o.tick_params(labelsize=5, length=1.5, pad=1)
    o.set_xlabel("offset from GNSS ref. (m)", fontsize=5.6, labelpad=1)
    o.yaxis.tick_right(); o.yaxis.set_label_position("right")
    o.set_ylabel("distance along the road (m)", fontsize=5.6, labelpad=1)
    o.set_title(r"corrected $\hat{\mathbf{x}}_k$, 10 % GNSS", fontsize=6.3, pad=2)

    # legend
    lg = fig.add_axes([0.893, 0.03, 0.105, 0.94]); lg.axis("off")
    handles = [Line2D([], [], color=C["lidar"], lw=2, label="LiDAR data"),
               Line2D([], [], color=C["imu"], lw=2, label="IMU data"),
               Line2D([], [], color=C["gnss"], lw=2, label="GNSS"),
               Line2D([], [], color=C["pole"], lw=2, label="snow poles"),
               Patch(fc=C["box_lidar"], ec=C["lidar"], label="LiDAR-only\nodometry"),
               Patch(fc=C["box_lio"], ec=C["imu"], label="LiDAR-inertial\nodometry"),
               Patch(fc=C["box_fixed"], ec=C["muted"], label="unchanged stage"),
               Line2D([], [], color=C["imu"], lw=0.9, ls=(0, (2, 2)), label="IMU used once"),
               Line2D([], [], color=C["ink"], lw=2, label="GNSS reference"),
               Line2D([], [], color=C["lidar"], lw=1, label=f"FastReg\n(med. $e_k$ {strip['FastReg'][2]:.2f} m)"),
               Line2D([], [], color=C["imu"], lw=1, ls="--",
                      label=f"FAST-LIO2\n(med. $e_k$ {strip['FAST-LIO2'][2]:.2f} m)"),
               Line2D([], [], color=C["gnss"], marker="o", ls="", ms=3.5, label="GNSS fix"),
               Line2D([], [], color=C["pole"], marker="x", ls="", ms=3.5, label="surveyed pole"),
               Line2D([], [], color=C["pole"], marker="o", mfc="none", ls="", ms=4, label="detected pole")]
    lg.legend(handles=handles, loc="center", fontsize=5.2, frameon=True, edgecolor="#d0cfc9", title="Legend",
              title_fontsize=6.0, handlelength=1.4, handletextpad=0.5, labelspacing=0.55, borderpad=0.5)

    out = P.FIGS / "fig_pipeline"
    fig.savefig(out.with_suffix(".pdf")); fig.savefig(out.with_suffix(".png"), dpi=300)
    print("written", out)


if __name__ == "__main__":
    main()
