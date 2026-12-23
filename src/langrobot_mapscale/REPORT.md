# LangRobot map scaling: teammate filtering, and why the stop at step 3

Branch `feat/teammate-filtering` (from `feat/inter-robot-safety`). The previous report is `REPORT_interrobot_safety.md`.
Run data: `~/ackermann_ws/validation_logs/20261218/step1_residue_unfixed/` and `.../step3_filter_fixed/`.

## 1. Headline

- **Safety is NOT established.** No guard or reservation result in this branch is a safety result. Steps 4 and 5 were not run.
- **The hypothesis is not confirmed.** Teammates did remain in the scan (seven robots), and the fix removes about 94% of them. Pose error did not fall materially or reliably: the median improved, but large jumps remain and happen when no teammate point is left in the scan. The brief says to stop there, so I stopped.
- Every run here is one run per configuration, 300 s (n1) or 600 s (n2, n7) of sim time, not the 1200 s campaign runs. They are measurement runs for steps 1 and 3, not results for coverage or division.

## 2. Step 1: how many scan points belong to a teammate (unmodified stack)

Ground truth is used only in `eval/residue.py` (the evaluator). A return belongs to a teammate when its end point, computed from the true sensor pose, is inside the true 0.34 x 0.20 m outline grown by 4 cm. "Filtered" is `/robotN/scan_filtered`, the scan SLAM sees. Scans before 35 s are excluded (the filter holds scans back until all poses are known).

| | n1 | n2 | n7 |
|---|---|---|---|
| scans counted | 0 (no teammate exists) | 2596 | 12988 |
| teammate points per scan, before filter | 0 | 0.363 | 3.275 |
| teammate points per scan, after filter | 0 | 0.000 | **0.419** |
| scans containing any teammate point, before | 0 | 14.1% | 85.0% |
| scans containing any teammate point, after | 0 | 0.04% | **15.3%** |
| share of teammate points surviving | | 0.1% | **12.8%** |

Residue exists only at seven robots. It is small in absolute terms: 0.42 points of about 278 valid returns per scan (0.15%). By robot it ranges from 0.27 to 0.77 points per scan. In n7 it grows with run time (0.14 to 0.87 per scan across 100 s bins).

Why the old filter leaks: it removes returns within 0.30 m of each teammate's **published** pose. The published pose is the SLAM pose, so the filter misses whenever that pose is off by more than about 0.10 m (0.30 m disc minus the 0.197 m half-diagonal).

## 3. Step 2: the filter fix

**Mechanism: scan-cluster removal gated by published poses, added after the existing exclusion disc.** A scan cluster is removed when it is robot-sized (extent at most 0.45 m), has no nearer return touching either end (it stands in front of its background), and has a point within 1.00 m of a published teammate pose.

Why this one: the disc fails because the published pose is wrong, so the fix must be able to find the robot in the scan itself, and a robot is a small isolated object. Dynamic-point removal would need a map memory and a drifting frame, which is the thing that is broken. A larger disc would delete walls, and no radius covers errors of 0.5 to 2.9 m.

Constants (`logic.py`, `CLUSTER_GATE`, `CLUSTER_GAP`, `CLUSTER_MAX`) were fixed from the robot geometry before any measurement of the fix and were not tuned. No ground truth: inputs are the scan and `/team/pose` only.

**Named as: BUG FIX** (teammate returns survived in the scan SLAM sees). Same code runs in n1, n2 and n7 (it is a no-op in n1, which has no teammate). Unit tests: 25 pass, including a wall beside a teammate that must stay. One design mistake was caught by a test before any run: wall fragments left beside a teammate looked robot-sized. The "no nearer return touches an end" rule fixes it.

Cost of the fix, measured: wall points removed per scan rose from 1.42 to 1.66 (n7) and from 0.00 to 0.71 (n2). Some real obstacle returns are removed near teammates.

## 4. Step 3: residue and pose error, before and after

Same runs, same windows, one run each. Pose error = SLAM + known-spawn pose against ground truth (`eval/pose_error.py`, after 35 s, no alignment, so a drifting frame counts as error). RPE over 10 s.

| | n1 before | n1 after | n2 before | n2 after | n7 before | n7 after |
|---|---|---|---|---|---|---|
| teammate points / scan after filter | 0 | 0 | 0.000 | 0.000 | 0.419 | **0.072** |
| scans with residue | 0 | 0 | 0.04% | 0% | 15.3% | **4.7%** |
| ATE RMSE, mean over robots (m) | 0.037 | 0.042 | 0.018 | **0.080** | 0.349 | 0.220 |
| RPE 10 s RMSE (m) | 0.033 | 0.047 | 0.017 | 0.042 | 0.500 | 0.176 |
| share of samples with error > 0.13 m | 0 | 0 | 0 | 9.5% | 20.7% | 6.9% |
| share of samples with error > 0.5 m | 0 | 0 | 0 | 0 | 12.7% | 3.2% |
| largest error (m) | 0.11 | 0.13 | 0.10 | 0.30 | 1.54 | **2.92** |
| yaw error RMSE (deg) | 0.56 | 0.74 | 0.36 | 0.86 | 1.58 | 0.39 |

Reading it:

- The filter did its job on the scan: n7 residue fell by 6x.
- Pose error in n7 improved in the median and in how often it is large (ATE 0.35 to 0.22, error above 0.5 m from 12.7% to 3.2% of samples). It did **not** remove the large jumps: the largest error got worse, 1.54 to 2.92 m.
- n2 got worse (ATE 0.018 to 0.080). n1, which the fix cannot touch, moved by 0.005 m.
- **I cannot call this a material fall.** The noise floor is wide: two earlier n2 runs of the same code gave ATE 0.058 and 0.018, and the two n7 runs had different traffic (a teammate within 1 m in 1.2% of scans before and 16% after), so they are not a controlled pair.
- Excursions above 0.5 m last 5 to 17 s in robots 1 and 4 and show **zero** teammate points in the scan during them. Those are pose jumps (SLAM or merge re-alignment), not drift from phantom teammates. Before the fix, six of seven robots peaked at 1.48 to 1.54 m, nearly the same number for each, which points at something shared (a common event) and not at per-robot scan contamination.

**Conclusion: the hypothesis, as the single cause of drift, a blind guard and a wrong merged frame, is not supported.** Teammate returns are a real contaminant at seven robots and are now mostly gone, but they are not what produces the multi-metre pose jumps. Per the brief I did not go on to steps 4 and 5.

## 5. Steps 4 and 5: not done

- **Step 4 (guard and reservation re-evaluation): not run.** The guard's estimate error is therefore known only from the earlier campaign: the estimate was off by more than its 0.13 m margin in 26% of n7 samples (`REPORT_interrobot_safety.md`). That stands, and it is the reason the n7 zero-contact result is not evidence of safety.
- **Step 5 (division in a corrected frame): not run.** The last division numbers (duplicated exploration 0.95 against 0.97 before, n7) were measured in a frame that drifts, so they do not answer the research question either way.

## 6. The cost of coordination (kept, separate from safety)

From the previous campaign, two robots, one run each, same code otherwise (details and ablation in `REPORT_interrobot_safety.md`): route reservation raised time to 75% coverage from **498 s to 957 s**, and cut total path from **231 m to 149 m** (path a robot does not drive because it waits or gives the goal back). The control run without any layer reached 75% at 528 s with 230 m, so the effect is outside the run-to-run spread. This is what coordination costs. It is not a safety result.

## 7. What is proven and what is not

Proven (measured here, one run each):
- At seven robots, the old filter leaves teammate points in 15% of scans; at one and two robots it leaves essentially none.
- The new filter removes about 94% of that residue, at the price of some wall points near teammates.
- Removing the residue did not remove the large pose jumps. Those occur with no residue present.

Not proven:
- That the residue contributes to drift at all (the median improved, but one run each cannot separate it from traffic and run-to-run variation).
- That the guard's estimate is trustworthy at seven robots. It was not in the earlier campaign, and I have not re-measured it.
- That any zero-contact run is safe.
- Anything about division in a corrected frame.

## 8. Deviations and logging

- Step 1 and step 3 runs are 300/600 s, not 1200 s (cost and purpose: residue and pose error need a fixed window, not coverage).
- No retries; each run's `attempts.jsonl` shows one attempt. The manifest lists the filter change under `teammate_filter`.
- `eval/residue.py` writes no rows for n1 (no teammate exists), so n1's residue is zero by construction, not by measurement.
- The residue recorder adds CPU load in n7; these runs are not resource measurements.
- Ground truth is used only in `eval/residue.py` and `eval/pose_error.py`.

## 9. The single most important thing left

Find what makes the pose jump by 1 to 3 m for 5 to 17 s with no teammate in view. The first thing to check is the merge and per-robot SLAM re-alignment events (loop closures in slam_toolbox, and the merger) against the jump times in `step3_filter_fixed/n7/estimate.csv`. Until that is understood, any guard or reservation built on `/team/pose` cannot be called safe.

## 10. Git

Branch `feat/teammate-filtering`; commits cd284f9 (evaluator tools), 4d0c554 (filter). The report commit is the last one on the branch. Nothing pushed, nothing on main.
