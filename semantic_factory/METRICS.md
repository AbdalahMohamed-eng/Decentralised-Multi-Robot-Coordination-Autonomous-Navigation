# Frozen metric specification — `metrics-spec/1.0`

Status: **FROZEN on 2026-12-18, before any run.** The metric *list* is exactly the brief's §6. The brief does not fix
formulas or thresholds; the ones below were the harness author's choices (table in §9), and the owner approved them
on 2026-12-18 (approval given in the session conversation; scope: the §9 choices as written). §10 is a list of known
limitations, disclosed and not separately approved. **Any change from here on creates `metrics-spec/1.1`, is logged as a
deviation in `REPORT.md`, and must not be made after a study run has seen data.** The code that implements this is
`semantic_eval/` (parameters in `semantic_eval/spec.py`). `FROZEN.json` records the SHA-256 of this file and of `spec.py`,
and `tests/test_frozen.py` fails if either changes.

One evaluator run = one semantic map = one *(configuration, depth source)* cell. The study has 3 × 2 = 6 cells
(1, 2, 7 robots × `sim_metric`, `monocular_relative`). Nothing is averaged across cells.

## 0. Conventions

World frame: origin at the SW interior floor corner, x east, y north, z up; metres; yaw ψ in radians about +z.
A box is `b = (c, ψ, s)`: centre `c = (cx, cy, cz)`, size `s = (sx, sy, sz)` along the box's own axes.
Ground truth `G` = `worlds/factory_inventory.json` (127 objects, derived from `worlds/factory.sdf`). Records `R` = the
semantic map's `records`. Raw detections `D` = the map's `detections`. Class set `C` = {machine, rack, pallet, door,
forklift, workbench, barrier, obstacle}; a record or detection of any other class is a validation error.

**A metric that cannot be computed is returned as `{"value": null, "not_computed": "<reason>"}`. It is never 0 and never NaN.**

Summary statistics `stats(x)`: n, mean, RMSE = √mean(x²), min, max, and p50 / p90 / p95 by linear interpolation
(numpy default).

## 1. Detection precision and recall per class; mAP

**IoU.** `IoU3D(a,b) = V∩ / (Va + Vb − V∩)`, with `V∩ = Area_BEV(a∩b) · max(0, overlap_z)`, `Va = sx·sy·sz`,
BEV intersection by convex polygon clipping of the yaw-rotated rectangles.

**Matching M1 (per class c, per threshold θ).** Records of class c sorted by confidence descending (ties: `record_id`).
Each takes the *unmatched* ground-truth object of class c with the largest `IoU3D`; it is a TP if that IoU ≥ θ (the
object is then consumed), otherwise an FP. Unconsumed objects are FN. θ ∈ {0.25 (primary), 0.50}. All records in the
map are evaluated; no extra confidence threshold is applied by the evaluator.

- `Precision_c = TP_c / (TP_c + FP_c)` — not computed if the class has no records.
- `Recall_c = TP_c / N_c`, `N_c` = ground-truth objects of class c.
- `AP_c` = all-point interpolated area under the precision–recall curve of the confidence-ranked records:
  with `r_i`, `p_i` the cumulative recall/precision after the i-th record, `p̃_i = max_{j≥i} p_j`,
  `AP_c = Σ_i (r_i − r_{i−1}) · p̃_i`, `r_0 = 0`. No records ⇒ `AP_c = 0`.
- `mAP = mean_c AP_c` over classes with `N_c > 0` (all 8 here). Reported at θ = 0.25 and θ = 0.50.

## 2. Semantic mIoU against the object list

BEV raster, 0.05 m cells, extent x ∈ [−0.5, 48.5], y ∈ [−0.5, 30.5] (covers the wall plane so doors are inside).
For class c: `Gc` = union of ground-truth footprints (sx × sy rectangles at yaw ψ), `Pc` = union of record footprints
of class c; a cell is set iff its centre lies inside. `IoU_c = |Gc ∩ Pc| / |Gc ∪ Pc|`;
`mIoU = mean_c IoU_c` over the 8 classes. **The background/free class is excluded** (including it would add a
near-1.0 term and inflate the mean). Unexplored objects have no record, so they lower IoU by construction.

## 3. 3D localisation error (m) and orientation error (deg)

**Matching M2 (records ↔ ground truth, one-to-one).** Candidate pairs: same class and
`‖c_record − c_gt‖₂ ≤ 2.0 m` (the gate). Pairs taken greedily in ascending distance; each record and each object used once.
Unmatched records and unmatched objects are *counted and reported next to the error statistics*; the error statistics
cover matched pairs only, so **always read them together with the unmatched counts.**

- `e_loc = ‖c_record − c_gt‖₂` (3D); also `e_xy` (horizontal) and `e_z`.
- Orientation: `e_ψ = min(|wrap(ψ_r − ψ_g)|, π − |wrap(ψ_r − ψ_g)|)` in degrees ∈ [0°, 90°] — **modulo 180°**
  (a box, and a box fit to depth, cannot tell front from back; forklift heading is therefore not evaluated).
  Only for ground-truth objects with `max(sx,sy)/min(sx,sy) ≥ 1.2`; near-square objects are excluded and counted.

## 4. Depth scale error, reported separately from localisation error (brief §2)

Per raw detection, using the **viewing ray** (matching M3, §5) so a wrong depth scale cannot change which object a
detection is credited to:

- **Primary scale error** `ρ = depth_est_m / depth_ref_m`, when the layer logs both for the detection:
  `depth_est_m` = the depth value that was back-projected, `depth_ref_m` = the median simulated-depth-sensor depth in
  the same box, logged for evaluation only and never used by the monocular pipeline. Reported: `stats(ρ)` and median ρ.
  Scale error is `ρ − 1` (ρ = 1 is perfect). Needs no ground-truth object pose.
- **Proxy** `ρ_gt = ‖p̂ − cam‖ / ‖c_g − cam‖` for the ray-assigned object g. Always computed, **biased for large objects
  seen in part** (the reported centre is the visible part's centre): use it to compare depth sources, not as a calibration.
- **Localisation (detection level)** `‖p̂ − c_g‖` and the **ray lateral offset** (distance from `c_g` to the viewing
  ray) — the error that remains once range is ignored.

Record-level localisation (§3) is the end-to-end number; this section isolates how much of it is range scale.

## 5. Association: correct merges, splits, wrong merges

**Matching M3 (detection → physical object).** Detection `d` observed object `g` iff `g` is of `d`'s class, lies in
front of the camera, and the ray from `cam` through `p̂` passes within `r_g = max(0.5 m, ½·√(sx²+sy²))` of `c_g`;
if several qualify, the smallest `lateral_offset / r_g` (ties: id). Otherwise `d` is unassigned (a false-positive detection).

For each record `r`: `G(r)` = set of objects of its assigned member detections; for each object `g`: `R(g)` = set of
records containing a detection assigned to `g`.

- **Split** (one object → ≥ 2 records): `splits = Σ_g (|R(g)| − 1)` over objects with |R(g)| > 1.
- **Wrong merge** (≥ 2 objects → one record): `wrong_merges = Σ_r (|G(r)| − 1)` over records with |G(r)| > 1.
- **Cross-robot opportunity:** an object with assigned detections from ≥ 2 distinct robots.
- **Correct merge:** an opportunity object `g` for which some record has `G(r) = {g}` and contains detections of `g`
  from ≥ 2 distinct robots. `correct_merge_rate = correct / opportunities`.
- Also reported: detections in no record; false-positive members; up to 10 concrete examples of each kind
  (object ids, record ids, robots) for the report.
- Single-robot configuration: `correct_merges` and the rate are *not computed* (no cross-robot opportunity); splits and wrong merges still are.

## 6. Latency per frame and sustained detection rate

Input: `frame_log` — **every scheduled detection tick, processed or skipped** — with the configured target rate.
Per robot: latency of a processed frame = `t_done − t_capture`; report `stats`. `dropped` = scheduled − processed.
`sustained_rate = processed / (max t_done − min t_capture)`. A robot is **sustained** iff `dropped = 0` and
`sustained_rate ≥ 0.95 × target`. A configuration that is not sustained is reported as such; frames are never dropped
without a log entry. No `frame_log` ⇒ not computed.

## 7. Object-list coverage

An object is *found* iff it is matched in M2 (same class, ≤ 2.0 m). Reported: found / total overall and per class,
the list of missed ids, and `found_any_class` (M2 with the class condition removed) so class confusion is visible.

## 8. Inputs the evaluator needs (`semantic_map/1`)

```
run:        configuration, n_robots, depth_source ("sim_metric"|"monocular_relative"), simulation_only (bool), association_rule (text)
records[]:  record_id, class, position[3], yaw_rad, dimensions[3], confidence, observed_by[], last_observed_s, member_detections[]
detections[]: detection_id, robot, frame_id, t_s, class, confidence, position[3], yaw_rad, dimensions[3],
              camera_position[3]            (+ optional depth_est_m, depth_ref_m)
frame_log:  target_rate_hz, frames[]: robot, frame_id, t_capture_s, t_done_s|null, processed
```
`detections` must be the raw per-frame world-frame detections *before* association; `member_detections` says which
record each ended up in. Without them §4–§5 are not computed.

## 9. Choices the brief did not specify (approved 2026-12-18)

| Choice | Value | Why |
|---|---|---|
| Matching metric for P/R/AP | 3D IoU, θ = 0.25 primary and 0.50 | 0.25 tolerates range error from a single camera; 0.50 is the stricter reference |
| Gate for localisation / coverage (M2) | 2.0 m centre distance | racks are 5.7 m long; neighbouring same-class objects are ≥ 1.1 m apart |
| Detection → object assignment (M3) | viewing ray, not position | a range error must not change identity |
| Orientation symmetry | modulo 180°, aspect ≥ 1.2 | box fit cannot resolve heading |
| mIoU | BEV, 0.05 m, 8 object classes, no background | see §2 |
| AP interpolation | all-point | standard, parameter-free |
| Sustained | ≥ 95 % of target and zero drops | "state a rate and say if it can't be held" |
| Percentiles | p50/p90/p95 | |

## 10. Known limitations of the metrics themselves

- **L1 — thin objects.** Doors (0.12 m) and barriers (0.1 m) are 2–3 cells thick; a 0.1 m position error drives their BEV
  IoU toward 0. Their mIoU and AP will be low for any camera-based method; read them with `e_loc`, not instead of it.
- **L2 — M2 gate truncates.** A record > 2.0 m from every same-class object is "unmatched", not an error sample. With a wrong
  monocular scale this removes the worst cases from `e_loc`; the unmatched counts carry that information (§3).
- **L3 — proxy scale bias** for large partially viewed objects (§4); the primary `ρ` has no such bias but needs `depth_ref_m`.
- **L4 — ray ambiguity.** Two same-class objects on one ray resolve to the smaller normalised offset, not to the nearer one.
- **L5 — heading** of forklifts is not scored (mod-180°).
