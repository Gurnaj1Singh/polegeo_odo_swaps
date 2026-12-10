# Per-stage runtime, YOLOv5 signal detector (run 2026-11-05, idle laptop)

Intel Core i7-13700HX, 16 GB RAM, NVIDIA RTX 5050 Laptop GPU. ms per frame inside the surveyed pole section
(2,151-2,173 frames), where every stage runs; GNSS 0 %. See README.md for the stage split.

| Stage (ms/frame) | Published FastReg | FastReg, this laptop | KISS-ICP pipeline |
|---|---|---|---|
| LiDAR odometry | 210.0 | 254.0 | 10.9 |
| Pole geolocation | 25.3 | 19.7 | 19.4 |
| Vehicle geolocation | 10.2 | 16.3 | 13.3 |
| Total | 245.5 | 290.0 | 43.6 |
| Odometry share | 85.5 % | 87.6 % | 25 % |

Sources
- LiDAR odometry: FastReg `outputs/fastreg/timing.json` (network on the GPU + Open3D RANSAC on the CPU per scan
  pair, `torch.cuda.synchronize()` before the time is read; scan loading and FastReg's 0.3 m voxel sampling run BEFORE
  the timer and are not included, so 254.0 ms is a lower bound; mean over all 5,418 pairs, median 253.1 ms);
  KISS-ICP `out/kiss_icp_mt/timing.json` (CPU, TBB default threading, `register_frame`, which includes KISS-ICP's own
  preprocessing: range crop, de-skewing, voxel downsampling; mean 10.88 ms, median 10.88 ms over all 5,419 scans;
  reading scans from the bag into .npy is done once beforehand and not included).
- ROS bag preprocessing is NOT in the table (neither pipeline):
  - images + GNSS + IMU for the geolocation stages: the original script's `bag_load` stage, 37.41 s (KISS-ICP run) /
    36.76 s (FastReg run) for the drive = 6.9 / 6.8 ms per frame over 5,420 frames. It reads the full 41 GB bag
    (incl. the camera topics the reduced bag of the published setup did not contain) and all four LiDAR image
    streams, of which the signal model uses two (signal, range).
  - point clouds for the odometry (`scripts/00_extract_scans.py`: /ouster/points -> xyz + per-point time, .npy):
    ~135 s for 5,419 scans = ~25 ms per scan; FastReg also needs reflectivity, extracted separately: ~98 s = ~18 ms
    per scan. Not timed by a timer: first-to-last output file write time, so it includes writing .npy to disk.
- No warm-up frames are excluded in any stage; model loading is excluded. YOLOv5 has no explicit CUDA synchronize,
  but its NMS (boolean indexing of GPU tensors) and box drawing force the host to wait for the GPU inside the timed
  pole-geolocation interval. YOLOv5 inference alone (original script's own timer): mean 9.36 ms, median 8.31 ms over
  2,173 frames (`fasterlio_integration/output/timing_FastReg_gnss_percentage_gnss0.json`).
- Pole / vehicle geolocation: `out/stage_kiss_icp.json`, `out/stage_fastreg_run.json` from `timed_GNSS_percentage.py`
  (the original script with stage timers). Same code for both columns; the vehicle-geolocation difference
  (13.3 vs 16.3 ms) is run-to-run variation of identical code (prints, per-frame matplotlib scatter calls).
- Over all 5,420 frames instead of the pole section: pole 7.7 / 7.9 ms, vehicle 5.3 / 6.5 ms (KISS-ICP / FastReg).
- Validity check: the runs reproduce the localization errors of `results/snowpole_all_methods.csv` at 0 % GNSS
  (KISS-ICP 7.70 m, FastReg 11.01 m; `fasterlio_integration/output/timing_comparison.csv`, where the original's
  timer tags both rows "FastReg").
- Earlier KISS-ICP figure (54.0 ms, `outputs/kiss_icp/timing.json`) was single-threaded, pinned to one core, with
  GenZ-ICP and MAD-ICP running at the same time; superseded by this measurement.

# Per-stage runtime, YOLO11n Combination 4 detector (run 2026-11-06, idle laptop) - used in the paper

`timed_GNSS_percentage_comb4.py` = `timed_GNSS_percentage.py` with (1) the YOLOv5 model replaced by
`models/yolo11n_comb4_final.pt` on the Combination 4 image exactly as `scripts/03_cache_detections.py --input comb4`
(near-IR, signal, reflectivity >> 8, BGR, 16-row grey padding, imgsz 1024, conf 0.6, iou 0.7, max_det 300), and
(2) `cv2.waitKey(1)` removed (diff the two files). `waitKey` only polls the unused OpenCV display window; with
ultralytics loaded it crashed the interpreter in all three first attempts ("PyEval_RestoreThread: ... GIL is
released"; logs in `out/comb4_attempt1_crashed/`), and it costs ~15.6 ms per call on this machine, called once per pole
correction: ~2.6 ms of the 13.3-16.3 ms vehicle geolocation of the YOLOv5 runs above. Driver:
`run_runtime_study_comb4.sh`; stage files `out/stage_comb4_<method>.json`.

ms per frame inside the surveyed pole section (2,161-2,173 frames); GNSS 0 %.

| Stage (ms/frame) | FastReg | FAST-LIO2 | Faster-LIO |
|---|---|---|---|
| LiDAR odometry | 254.0 (GPU) | 13.5 (CPU) | 19.4 (CPU) |
| Pole geolocation | 20.8 | 20.0 | 19.7 |
| Vehicle geolocation | 11.6 | 11.8 | 11.6 |
| Total | 286.5 | 45.3 | 50.7 |
| Odometry share | 88.7 % | 29.9 % | 38.2 % |
| Speed-up of total vs FastReg | 1.0x | 6.3x | 5.7x |
| Real-time factor (100 ms / total) | 0.35 | 2.2 | 2.0 |

- Odometry: own timers (FastReg `outputs/fastreg/timing.json` 254.03; FAST-LIO2 `outputs/fastlio2/timing.json`
  10.65 + 2.89 preprocessing; Faster-LIO `outputs/fasterlio/run.log` 13.06 + 6.31 preprocessing).
- YOLO11n inference alone (original timer): median 9.90 / 9.58 / 9.95 ms, mean 12.52 / 12.02 / 12.72 ms.
- Over all 5,420 frames instead: pole 8.36 / 7.99 / 7.87 ms, vehicle 4.66 / 4.69 / 4.63 ms.
- Validity: the runs reproduce `results/snowpole_all_methods_comb4.csv` at 0 % GNSS exactly (11.26 / 10.03 / 8.63 m;
  `fasterlio_integration/output/timing_comparison.csv` rows 3-5).
