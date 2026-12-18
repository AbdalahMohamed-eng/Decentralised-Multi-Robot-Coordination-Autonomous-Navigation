# Offline harness report — SYNTHETIC, not a result about the real system

Every number below comes from a **synthetic detection generator** (`synthgen/`) driven through the **same association module and
evaluator** the real study will use. No ROS 2, Gazebo, GPU, depth model or camera was involved, and the factory world has never been
loaded in Gazebo. Each figure answers "does the evaluator/association behave as designed against known truth", **not** "how well does
the real system perform". The study's own `REPORT.md` is untouched and still empty.

Raw data: `offline/results/{axes_check,axes_rows,sensitivity,configs}.json` (every file carries a SYNTHETIC label). Runner: `offline/sweep.py`.

## 1. What was built

| Part | Files | Notes |
|---|---|---|
| Synthetic generator | `synthgen/generator.py` | knobs: position σ (m), bearing σ (°), yaw σ, dimension σ, miss rate, false positives per frame (and their confidence), class confusion, two depth modes (`sim_metric`, `monocular_relative` with scale bias, per-robot and per-frame scale σ), single-worker compute model with dropped frames. The only code that reads the inventory besides the evaluator's scoring step. 7 **fixture** tours — not the LiDAR study's poses. |
| Association | `semantic_pipeline/association.py`, rule in `offline/ASSOCIATION.md` | pure Python + numpy; takes detection records only; raises on any unexpected field (e.g. `gt_id`, `depth_ref_m`). **The rule was specified for the first time in this task** (METRICS §5 only scores association). Parameters fixed a priori, not tuned. |
| Back-projection / map | `semantic_pipeline/{backproject,semantic_map}.py` | round trip exact to 1e-8 (tested) |
| Pipeline | `offline/pipeline.py` | generator → strip `depth_ref_m` → associate → `semantic_map/1` → evaluator; also a truth *oracle* for association (splits / wrong merges counted from generator truth). |
| Evaluator proof | `tests/test_evaluator_closed_form.py`, `offline/sweep.py axes`, `offline/expectations.py` | closed-form checks and noise sweeps; expectations committed before the first sweep (edc3de3). |
| Sensitivity | `offline/sweep.py sensitivity` | fine grids, 5 seeds, onset criteria pre-registered. |
| ROS 2 package | `ros2/` | files only; never built (§5). |

**Isolation, and how I read the rule.** "The association module and the metrics never see ground truth" is read as: detection
generation downstream code (association, back-projection, map assembly) never does — enforced by `tests/test_isolation.py` (planted
leaks are caught). The *evaluator's scoring step* necessarily reads the inventory; that is the one allowed reader besides the
generator. If the metrics must be ground-truth-free in a stronger sense, no metric in METRICS.md could be computed.

### Amendment A1 to the frozen spec — owner-approved ("Approved a1", after this report's sweeps)

Proving the evaluator against generator truth exposed two defects in `metrics-spec/1.0`, so the spec is now **1.1 (now approved)**
(METRICS.md §11, FROZEN.json history keeps the approved 1.0 hashes):
- the detection→object step (M3, ray rule) credited ~1.9 % of *true* detections to a same-class object 11–16 m further along the ray → 35 spurious splits / 36 wrong merges where truth had 0 / 0. Fixed with a reference-surface-point rule (M3 accuracy 98.5 % → 99.96 % at 0.08 m / 0.5° noise);
- coverage was inflated by duplicate records inside a flat 2.0 m gate; M2 gate is now object-relative.
**Approved by the owner after the sweeps** (no study run had used 1.1). Approval changed only the status wording in METRICS.md; `semantic_eval/spec.py` and every formula are unchanged, so the sweeps ran on the approved formulas.

## 2. Noise sweep: does each metric move the right way? (7 robots, 3 seeds)

Verdict: **every pre-registered expectation holds in the end, but not all held first.** First sweep (edc3de3 expectations): 5 of 11
axes were contradicted. Each was investigated before anything was changed; the **evaluator was not the cause in any case**
(table below); the expectations had ignored a mechanism. The original table is kept in `offline/expectations.py` (`EXPECT`), the
changes are in `REVISIONS` with reasons. This is a post-hoc revision, so treat the revised cells as weaker evidence than the untouched ones.

| Axis / metric | First-sweep result | Cause (checked) | Revision |
|---|---|---|---|
| position σ → splits | 0, 0, .7, 10, 194, 408, **400** (not monotone) | M3 accuracy falls to 0.28 at 1.6 m, so the evaluator undercounts; truth oracle keeps rising to 1285 | direction kept; saturation allowed; evaluator-vs-truth gap reported |
| position σ → e_yaw, scale_med | not flat at large σ | wrong merges/splits mix yaws; \|r+n\| is Rician: Monte-Carlo ratio 1.099 at r = 5 m, σ = 1.6, observed 1.092 | flat only up to 0.4 m |
| yaw σ → unmatched | 0 → 119, expected flat | the 45° yaw gate splits one elongated object; unmatched tracks truth-oracle splits within 1 | `unmatched ≈ oracle splits` |
| FP/frame → e_loc | 0.031 m vs 0.030 limit | FP records inside an unseen object's gate | tolerance 0.03 → 0.05 m (a guessed tolerance, widened; stated plainly) |
| confusion → recall, cov_same | −0.008 | 7 robots see each object many times, so a correct-class record survives until confusion ≈ 1 (1 robot: 0.276 → 0.247 at 0.6) | levels extended to 0.9, 0.98: recall 0.92 → 0.75 → 0.34 |
| confusion → e_loc | 0 → 0.13 m | composition: with zero position noise, matched records become chance records | **no longer asserted** |
| mono bias → e_loc | non-monotone | mean over matched records only; large errors become `unmatched` (checked V) | min at bias 1 + unmatched |

Final response (3-seed means; full tables below). Metric-by-axis, the headline directions:
mAP/mIoU/recall fall with position, bearing, yaw, dimension noise, misses, confusion and with scale bias; precision falls with false
positives; `cov_any` stays flat under confusion while `cov_same` falls; `scale_med` equals the injected bias (exact to 2 %);
`latency_p50` equals the service time; `sustained` flips exactly at service = 1/rate.

**`pos_sigma_m`** levels [0, 0.05, 0.1, 0.2, 0.4, 0.8, 1.6]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| mAP25 | D | 0.898, 0.898, 0.889, 0.816, 0.546, 0.268, 0.0738 | ok |
| mAP50 | D | 0.898, 0.894, 0.824, 0.703, 0.404, 0.157, 0.00788 | ok |
| mIoU | D | 0.896, 0.855, 0.801, 0.697, 0.406, 0.189, 0.1 | ok |
| e_loc | U | 4.48e-15, 0.0206, 0.0413, 0.0835, 0.237, 0.455, 0.773 | ok |
| det_err | U | 2.51e-16, 0.0801, 0.16, 0.322, 0.631, 1.12, 2.1 | ok |
| ray_lat | U | 7.2e-16, 0.0631, 0.126, 0.253, 0.478, 0.738, 1.07 | ok |
| unmatched | U | 0, 0, 0, 5.33, 191, 583, 1.12e+03 | ok |
| recall | D | 0.921, 0.921, 0.911, 0.853, 0.64, 0.344, 0.152 | ok |
| precision | D | 1, 1, 0.989, 0.885, 0.266, 0.0648, 0.0165 | ok |
| cov_same | D | 0.921, 0.921, 0.921, 0.921, 0.906, 0.719, 0.436 | ok |
| splits | Us (pre-registered **U**, revised) | 0, 0, 0.667, 10, 194, 408, 400 | ok |
| wrong | U | 0, 0, 0.667, 5, 30.3, 63.7, 64.7 | ok |
| merge_rate | D | 1, 1, 0.991, 0.934, 0.847, 0.669, 0.487 | ok |
| e_yaw | F_upto:0.4 (pre-registered **F**, revised) | 0, 0, 0, 0, 0.0119, 1.89, 4.64 | ok |
| scale_med | F_upto:0.4 (pre-registered **F**, revised) | 1, 1, 1, 1, 1, 1.02, 1.09 | ok |

**`bearing_sigma_deg`** levels [0, 0.5, 1, 2, 4, 8]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| mAP25 | D | 0.898, 0.898, 0.87, 0.844, 0.671, 0.438 | ok |
| mAP50 | D | 0.898, 0.881, 0.85, 0.753, 0.514, 0.31 | ok |
| mIoU | D | 0.896, 0.866, 0.823, 0.739, 0.503, 0.266 | ok |
| e_loc | U | 4.48e-15, 0.0167, 0.0334, 0.0667, 0.156, 0.272 | ok |
| det_err | U | 2.51e-16, 0.0605, 0.122, 0.245, 0.445, 0.713 | ok |
| ray_lat | U | 7.2e-16, 0.0605, 0.122, 0.244, 0.43, 0.652 | ok |
| unmatched | U | 0, 0, 0, 3.33, 77.7, 279 | ok |
| recall | D | 0.921, 0.921, 0.906, 0.879, 0.745, 0.535 | ok |
| cov_same | D | 0.921, 0.921, 0.921, 0.921, 0.919, 0.84 | ok |
| splits | U | 0, 0, 1.33, 11.3, 70.7, 150 | ok |
| merge_rate | D | 1, 1, 0.981, 0.879, 0.793, 0.682 | ok |
| e_yaw | F | 0, 0, 0, 0.000594, 0.0124, 0.0847 | ok |
| scale_med | F | 1, 1, 1, 1, 1, 1 | ok |

**`yaw_sigma_deg`** levels [0, 5, 10, 20, 40, 60]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| e_yaw | U | 0, 1.06, 2.12, 9.54, 42.7, 42.6 | ok |
| mAP25 | D | 0.898, 0.896, 0.891, 0.855, 0.579, 0.51 | ok |
| mIoU | D | 0.896, 0.857, 0.81, 0.708, 0.483, 0.443 | ok |
| e_loc | F | 4.48e-15, 4.48e-15, 4.47e-15, 4.15e-15, 2.39e-15, 2.34e-15 | ok |
| det_err | F | 2.51e-16, 2.51e-16, 2.51e-16, 2.51e-16, 2.51e-16, 2.51e-16 | ok |
| unmatched | EQ_ORACLE:oracle_splits (pre-registered **F**, revised) | 0, 0, 0, 15, 115, 119 | ok |
| cov_same | F | 0.921, 0.921, 0.921, 0.921, 0.921, 0.921 | ok |
| scale_med | F | 1, 1, 1, 1, 1, 1 | ok |
| splits | U | 0, 0, 0, 15.3, 116, 120 | ok |

**`dim_sigma_frac`** levels [0, 0.1, 0.2, 0.4, 0.8]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| mAP25 | D | 0.898, 0.898, 0.898, 0.83, 0.585 | ok |
| mIoU | D | 0.896, 0.872, 0.841, 0.719, 0.357 | ok |
| e_loc | F | 4.48e-15, 4.48e-15, 4.43e-15, 1.33e-15, 2.6e-16 | ok |
| e_yaw | F | 0, 0, 0, 0, 0 | ok |
| cov_same | F | 0.921, 0.921, 0.921, 0.921, 0.921 | ok |
| scale_med | F | 1, 1, 1, 1, 1 | ok |

**`miss_rate`** levels [0, 0.1, 0.2, 0.4, 0.6, 0.8]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| recall | D | 0.921, 0.921, 0.921, 0.919, 0.898, 0.861 | ok |
| cov_same | D | 0.921, 0.921, 0.921, 0.919, 0.898, 0.861 | ok |
| cov_any | D | 0.921, 0.921, 0.921, 0.919, 0.898, 0.861 | ok |
| mIoU | D | 0.896, 0.896, 0.895, 0.889, 0.87, 0.829 | ok |
| mAP25 | D | 0.898, 0.898, 0.898, 0.891, 0.876, 0.821 | ok |
| n_det | D | 2.79e+03, 2.5e+03, 2.23e+03, 1.69e+03, 1.11e+03, 575 | ok |
| precision | F | 1, 1, 1, 1, 1, 1 | ok |
| e_loc | F | 4.48e-15, 4.53e-15, 0.00021, 0.00081, 0.00061, 0.00204 | ok |
| e_yaw | F | 0, 0, 0, 0, 0, 0 | ok |
| scale_med | F | 1, 1, 1, 1, 1, 1 | ok |

**`fp_per_frame`** levels [0, 0.5, 1, 2, 4]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| precision | D | 1, 0.162, 0.0886, 0.0515, 0.0294 | ok |
| mIoU | D | 0.896, 0.149, 0.0914, 0.0585, 0.0401 | ok |
| mAP25 | F | 0.898, 0.9, 0.899, 0.898, 0.898 | ok |
| recall | F | 0.921, 0.927, 0.929, 0.937, 0.945 | ok |
| e_loc | F_wide:0.05 (pre-registered **F**, revised) | 4.48e-15, 0.0141, 0.0227, 0.0279, 0.0308 | ok |
| n_det | U | 2.79e+03, 3.43e+03, 4.11e+03, 5.38e+03, 8.07e+03 | ok |

**`fp_per_frame@fp_conf_mean=0.85`** levels [0, 0.5, 1, 2, 4]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| precision | D | 1, 0.162, 0.0886, 0.0515, 0.0293 | ok |
| mAP25 | D | 0.898, 0.858, 0.811, 0.634, 0.447 | ok |
| recall | F | 0.921, 0.924, 0.929, 0.937, 0.942 | ok |
| e_loc | F_wide:0.05 (pre-registered **F**, revised) | 4.48e-15, 0.0149, 0.0241, 0.0304, 0.0335 | ok |

**`confusion_rate`** levels [0, 0.3, 0.6, 0.9, 0.98]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| cov_same | D | 0.921, 0.927, 0.934, 0.766, 0.36 | ok |
| cov_any | F | 0.921, 0.945, 0.945, 0.945, 0.945 | ok |
| recall | D | 0.921, 0.919, 0.913, 0.745, 0.336 | ok |
| precision | D | 1, 0.201, 0.154, 0.117, 0.0559 | ok |
| mAP25 | D | 0.898, 0.868, 0.713, 0.249, 0.0307 | ok |
| mIoU | D | 0.896, 0.159, 0.144, 0.119, 0.0715 | ok |
| e_loc | NOT_ASSERTED (pre-registered **F**, revised) | 4.48e-15, 0.0185, 0.0471, 0.0572, 0.131 | ok |

**`mono_scale_bias`** levels [0.5, 0.75, 1.0, 1.25, 1.5, 2.0]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| scale_med | ID | 0.5, 0.75, 1, 1.25, 1.5, 2 | ok |
| e_loc | MIN_AT_1 (pre-registered **V**, revised) | 1.28, 0.811, 4.63e-15, 0.768, 1.23, 1.12 | ok |
| mAP25 | V | 0, 0.0558, 0.898, 0.136, 0.00032, 0 | ok |
| mIoU | V | 0.0156, 0.134, 0.896, 0.168, 0.062, 0.0494 | ok |
| unmatched | V | 466, 300, 0, 241, 346, 431 | ok |

**`mono_robot_sigma`** levels [0, 0.05, 0.1, 0.2, 0.4]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| splits | U | 0, 11, 43, 102, 200 | ok |
| merge_rate | D | 1, 0.925, 0.775, 0.554, 0.333 | ok |
| e_loc | U | 4.63e-15, 0.134, 0.224, 0.356, 0.53 | ok |
| mAP25 | D | 0.898, 0.754, 0.62, 0.45, 0.284 | ok |

**`service_time_s`** levels [0.1, 0.3, 0.5, 0.7, 1.0, 1.5]

| metric | expected | values (3-seed mean) | verdict |
|---|---|---|---|
| latency_p50 | ID | 0.1, 0.3, 0.5, 0.7, 1, 1.5 | ok |
| dropped | U | 0, 0, 0, 662, 662, 882 | ok |
| sustained | EXACT: 1 iff service <= 1/rate | 1, 1, 1, 0, 0, 0 | ok |
| n_det | D | 2.79e+03, 2.79e+03, 2.79e+03, 1.4e+03, 1.4e+03, 922 | ok |

**Findings the sweep produced about the frozen metrics (not changed here; spec is frozen):**
- **mIoU is far more false-positive-sensitive than mAP.** 7 robots, `moderate` preset: mAP@0.25 0.859, mIoU **0.102** (clean 0.898 / 0.896). The raster has no confidence threshold, so every low-confidence false-positive box counts. A confidence cut for the raster needs a new spec version: see `METRICS_A2_PROPOSAL.md` (proposal only, spec 1.1 unchanged; a cut helps — 0.102 → 0.193 at τ = 0.5 — but how much depends on the false-positive confidence distribution, which is invented here, so no τ is proposed).
- Coverage can be credited by chance records (false positives landing in an unseen object's gate); `cov_same` rose by ~2 objects under confusion.
- `e_loc` is conditional on matched records; always read it with `unmatched`.

### Configurations (1 / 2 / 7 robots × two depth modes × three arbitrary presets; 3 seeds)
Presets are arbitrary illustrations (`moderate`: 0.1 m, 1°, 5° yaw, 5 % dims, 10 % miss, 0.5 FP/frame, 5 % confusion; monocular adds bias 1.2, scale σ 0.05 / 0.1 per robot). Fixture tours, not the real ones.
| robots / depth / noise preset | detections | records | mAP@0.25 | mIoU | recall | coverage (same class) | splits (evaluator / truth) | wrong merges (evaluator / truth) |
|---|---|---|---|---|---|---|---|---|
| 1r/sim_metric/clean | 438 | 35 | 0.283 | 0.293 | 0.276 | 0.276 | 0.0 / 0.0 | 0.0 / 0.0 |
| 1r/sim_metric/moderate | 491 | 145 | 0.256 | 0.099 | 0.239 | 0.270 | 3.3 / 0.0 | 0.0 / 0.0 |
| 1r/sim_metric/harsh | 633 | 390 | 0.130 | 0.039 | 0.105 | 0.207 | 22.7 / 19.3 | 1.0 / 0.7 |
| 1r/monocular_relative/clean | 438 | 35 | 0.283 | 0.293 | 0.276 | 0.276 | 0.0 / 0.0 | 0.0 / 0.0 |
| 1r/monocular_relative/moderate | 500 | 191 | 0.017 | 0.020 | 0.026 | 0.118 | 40.0 / 38.0 | 4.0 / 4.0 |
| 1r/monocular_relative/harsh | 623 | 476 | 0.000 | 0.013 | 0.005 | 0.060 | 108.7 / 113.7 | 11.0 / 13.0 |
| 2r/sim_metric/clean | 782 | 53 | 0.436 | 0.462 | 0.417 | 0.417 | 0.0 / 0.0 | 0.0 / 0.0 |
| 2r/sim_metric/moderate | 885 | 256 | 0.398 | 0.128 | 0.375 | 0.420 | 9.0 / 0.7 | 0.3 / 0.3 |
| 2r/sim_metric/harsh | 1146 | 702 | 0.251 | 0.053 | 0.231 | 0.370 | 45.0 / 32.0 | 2.7 / 2.3 |
| 2r/monocular_relative/clean | 782 | 53 | 0.436 | 0.462 | 0.417 | 0.417 | 0.0 / 0.0 | 0.0 / 0.0 |
| 2r/monocular_relative/moderate | 906 | 331 | 0.118 | 0.053 | 0.113 | 0.228 | 62.7 / 56.7 | 5.7 / 5.3 |
| 2r/monocular_relative/harsh | 1164 | 842 | 0.021 | 0.032 | 0.050 | 0.176 | 185.3 / 178.7 | 23.7 / 24.0 |
| 7r/sim_metric/clean | 2788 | 117 | 0.898 | 0.896 | 0.921 | 0.921 | 0.0 / 0.0 | 0.0 / 0.0 |
| 7r/sim_metric/moderate | 3143 | 823 | 0.859 | 0.102 | 0.890 | 0.929 | 27.0 / 1.0 | 2.0 / 0.3 |
| 7r/sim_metric/harsh | 3945 | 2182 | 0.509 | 0.045 | 0.564 | 0.911 | 178.7 / 126.7 | 23.7 / 9.3 |
| 7r/monocular_relative/clean | 2788 | 117 | 0.898 | 0.896 | 0.921 | 0.921 | 0.0 / 0.0 | 0.0 / 0.0 |
| 7r/monocular_relative/moderate | 3161 | 1070 | 0.188 | 0.051 | 0.323 | 0.640 | 269.0 / 244.3 | 28.7 / 24.3 |
| 7r/monocular_relative/harsh | 3967 | 2662 | 0.041 | 0.029 | 0.155 | 0.538 | 749.7 / 751.0 | 150.0 / 151.0 |

## 3. Sensitivity: when does association split one object, or merge two?

Criteria fixed before the sweep: **first event** = mean ≥ 1 event per run above the zero-noise level; **material** = mean ≥ 5 % of the
objects observed (≈ 6 of 117 at 7 robots, 2.7 of 53 at 2 robots). Thresholds are linear interpolations on the grid (resolution = grid
step: 0.1 m, 0.5°, 5°, 0.1, 0.05). Each cell is **evaluator count / truth-oracle count**; noise applied one axis at a time, every other axis zero,
metric depth, 5 seeds (the `background` rows add 5 % dims, 5° yaw, 2 % range noise; 3 seeds).
Units: position σ in m (isotropic 3D), bearing σ in degrees (applied to azimuth and elevation), yaw σ in degrees, dimension σ as a fraction, mono_robot_sigma as log-normal σ of the persistent per-robot range scale.

| case | objects observed | split: first event (evaluator / truth) | split: ≥5 % of objects | wrong merge: first event | wrong merge: ≥5 % |
|---|---|---|---|---|---|
| 7robots/clean/pos_sigma_m | 117 | 0.10 / 0.12 | 0.15 / 0.20 | 0.10 / 0.22 | 0.21 / 0.31 |
| 7robots/clean/bearing_sigma_deg | 117 | 0.83 / 1.63 | 1.54 / 2.09 | 0.83 / 2.62 | 1.57 / 4.01 |
| 7robots/clean/yaw_sigma_deg | 117 | 14.17 / 14.17 | 16.71 / 16.71 | 30.00 / 30.00 | — / — |
| 7robots/clean/dim_sigma_frac | 117 | 0.12 / 0.12 | 0.20 / 0.20 | 0.42 / 0.42 | — / — |
| 7robots/clean/mono_robot_sigma | 117 | 0.00 / 0.00 | 0.03 / 0.03 | 0.06 / 0.06 | 0.15 / 0.15 |
| 7robots/background/pos_sigma_m | 117 | 0.10 / 0.11 | 0.14 / 0.15 | 0.11 / 0.21 | 0.20 / 0.29 |
| 7robots/background/bearing_sigma_deg | 117 | 0.88 / 1.61 | 1.59 / 2.06 | 0.88 / 2.58 | 1.68 / 3.96 |
| 7robots/background/yaw_sigma_deg | 117 | 11.25 / 11.25 | 15.74 / 15.74 | 40.00 / 40.00 | — / — |
| 7robots/background/dim_sigma_frac | 117 | 0.11 / 0.11 | 0.16 / 0.16 | 0.40 / 0.40 | — / — |
| 7robots/background/mono_robot_sigma | 117 | 0.00 / 0.00 | 0.03 / 0.03 | 0.06 / 0.06 | 0.15 / 0.15 |
| 2robots/clean/pos_sigma_m | 53 | 0.17 / 0.20 | 0.21 / 0.21 | 0.24 / 0.27 | 0.36 / 0.38 |
| 2robots/clean/bearing_sigma_deg | 53 | 1.69 / 1.92 | 2.11 / 2.18 | 2.00 / 2.81 | 3.94 / 4.53 |
| 2robots/clean/yaw_sigma_deg | 53 | 15.00 / 15.00 | 16.72 / 16.72 | 30.00 / 30.00 | — / — |
| 2robots/clean/dim_sigma_frac | 53 | 0.13 / 0.13 | 0.19 / 0.19 | 0.50 / 0.50 | — / — |
| 2robots/clean/mono_robot_sigma | 53 | 0.02 / 0.02 | 0.05 / 0.05 | 0.20 / 0.20 | 0.24 / 0.24 |

**Reading (7 robots, truth oracle, clean):**
- **Splits (one object → two records):** position noise from **≈ 0.12 m** (material 0.20 m); bearing noise from **≈ 1.6°** (material 2.1°) — consistent with position (1.6° at ~5 m ≈ 0.14 m); yaw noise from ≈ 14° (the 45° gate); dimension noise from ≈ 12 %; inter-robot monocular scale disagreement from **σ ≈ 0.00–0.05** — the most fragile axis: at 0.05 log-σ per robot the truth oracle already counts 11 splits (0.6 wrong merges), at 0.10 it counts 45 (3.4).
- **Wrong merges (two objects → one):** position from **≈ 0.22 m** (material 0.31 m); bearing from ≈ 2.6° (material 4.0°); mono_robot_sigma from ≈ 0.06 (material 0.15). Yaw and dimension noise produced none below 30° / 40 % (first event) and no material level on the grid.
- 2 robots: thresholds are **higher** (fewer cross-robot opportunities: 53 observed objects, 5 opportunities at zero noise), e.g. position first split ≈ 0.20 m, wrong merge ≈ 0.27 m.
- Background noise moves the thresholds by < 0.02 m / 0.1° on the position/bearing axes, so the clean values are not artifacts of zero-noise idealisation.

**Evaluator versus truth.** The two agree where the evaluator can assign detections to objects, and diverge where it cannot:
- Yaw, dimension and monocular axes: evaluator = truth (no M3 ambiguity).
- Position and bearing: the evaluator reports **earlier** first events than the truth (bearing: first split 0.83° vs 1.63°) because a few mis-assigned detections (M3 accuracy falls below 99.9 %, see below) create spurious events; and **later/lower** at large noise, because mis-assignment saturates the count (position 1.6 m: 400 vs 1285 truth splits). **Use the truth thresholds above as the association's synthetic thresholds; the evaluator's numbers are what a real run could actually observe**, and a real run has no oracle, so its splits/wrong-merge counts will include these spurious events (here, in bearing, the evaluator's first event is at about half the truth value).
- M3 accuracy (detection → object, fills METRICS L4), 7 robots clean: position σ 0 / 0.2 / 0.4 / 0.8 / 1.5 m → 1.00 / 0.997 / 0.92 / 0.59 / 0.30 (the coarse axes sweep gives 0.28 at 1.6 m); bearing σ 0 / 1 / 2 / 4 / 8° → 1.00 / 0.999 / 0.993 / 0.90 / 0.64 (see `sensitivity.json`, curve `m3_acc`).

## 4. Limits of everything above

- Synthetic noise is injected independent Gaussian; real detector errors are correlated (by object, view angle, lighting) and heavy-tailed. Thresholds in σ are therefore **optimistic**.
- One fixed world, 3–5 seeds, 7 fixture tours. No variance estimates beyond the seed means.
- Presets and onset criteria are arbitrary but were fixed before the runs; expectation revisions were not (above).
- Association parameters were not tuned. A different rule would give different thresholds.
- The 1.1 amendment was approved after the sweeps were run; approval changed only status wording; formulas and `spec.py` are unchanged (hashes in FROZEN.json).

## 5. ROS 2 package — what it still needs

See `ros2/README.md` (node → module → missing INTERFACE.md items). In short: `association_node` needs nothing from INTERFACE.md;
`map_recorder_node` needs the stop condition (2) and robot ids (1); `detector_node` needs the camera intrinsics/mount/TF and the simulated depth
sensor (5), rates (3), robot ids (1), a detector plugin and a depth plugin (no model chosen). Footprint (4) is needed by nothing here.
Association is now incremental (`IncrementalAssociator`), proven identical to the batch result on 4 pipeline runs and by test, so the sensitivity study was **not** re-run and its thresholds stand. The reorder window the node uses is uncalibrated. Known gap: the detector's dropped-frame log needs a multithreaded executor.
Verified only by static tests (`tests/test_ros_package.py`), never built.

## 6. The single most important thing left

**Measure the real detector's noise and compare it with the thresholds in §3 — above all the inter-robot range-scale disagreement.**
Everything here shows the pipeline is *internally consistent*; nothing shows the real detector is below these thresholds. The monocular
axis is the one most likely to fail: association splits objects once per-robot scale disagreement is a few per cent, and monocular
depth is typically far worse than that. That requires the LiDAR study's interface (INTERFACE.md items 1–5) and a real or simulated camera.
(Amendment A1 is approved; metrics-spec/1.1 is the frozen spec.)
