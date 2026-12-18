# The cross-robot association rule

**Specified for the first time here.** `METRICS.md` §5 says how association is *scored*; the earlier harness never wrote the
rule that does the associating. This is that rule. It is implemented in `semantic_pipeline/association.py`, takes detection
records only, and never reads the ground-truth inventory (`tests/test_isolation.py`).
Its parameters are fixed a priori from the geometry of the factory and of the sensor, and are **not tuned**: the sensitivity
study (`REPORT.md`) measures how this rule behaves, so changing it changes every threshold reported there.

## Rule

Detections are processed in time order, one batch per (robot, frame). A detection `d` may join an existing record `r` iff

| # | Clause | Parameter (default) |
|---|---|---|
| a | same class | `class_must_match` = true |
| b | horizontal centre distance `≤ τ(d,r) = max(τ_min, κ·half_diag(r)) + η·range(d)`; `half_diag(r)` = ½√(sx²+sy²) of the record's fused box; `range(d)` = distance camera → reported position | `τ_min` = 0.5 m, `κ` = 0.5, `η` = 0.05 |
| c | if both are elongated (BEV long/short ≥ `elongated_aspect`), headings differ ≤ `yaw_gate_deg` (mod 180°) | 1.2, 45° |
| d | BEV sizes agree: long/long and short/short ratios, each way, ≤ `size_ratio_max` | 2.0 |
| e | cannot-link: `r` holds no detection from the same (robot, frame) — one object is seen once per frame | — |

Within a batch the candidate pairs are taken greedily in ascending distance, each detection and each record once; an
unassigned detection opens a new record. After each batch, records touched by it are compared with same-class neighbours and
**merged** iff b (min of the two gates, no range term), c, d hold and their (robot, frame) sets are disjoint (younger absorbed
by older; `merge_records` = true).

**Fusion.** Confidence-weighted mean of position and dimensions; heading by the confidence-weighted mean of the *doubled* angle
(headings are mod 180°); record confidence = 1 − Π(1 − cᵢ) (noisy-or, capped at 0.999); `observed_by` = robots; `last_observed_s` = latest `t_s`.
Every record is published (no minimum observation count, no confidence cut), because the metrics evaluate all records.

## Why these defaults (a priori)

- `τ_min` = 0.5 m: the nearest-neighbour spacing of floor pallets/obstacles in the factory is ≥ 1.1 m, so 0.5 m leaves a clear
  margin against wrong merges while tolerating ~0.2 m centre error.
- `κ` = 0.5: a large object's centre moves when a different part of it is seen; allow half its half-diagonal.
- `η` = 0.05: range-proportional uncertainty of a depth sensor (±5 % of range). This is the term that has to absorb *monocular*
  scale disagreement between robots; it is deliberately small, so large scale disagreement is expected to cause splits.
- `yaw_gate_deg` = 45° only for elongated objects (a square object has no defined heading mod 90°).
- `size_ratio_max` = 2: a monocular scale error of 2× is the largest the study intends to show.

## Known weaknesses (not fixed on purpose)

- Greedy, not optimal, assignment inside a batch.
- Position gate is isotropic; real depth error is larger along the viewing ray than across it.
- A record's size comes from the visible part, so a large object seen from two sides can look like two objects.
- Class confusion cannot be repaired: a detection with a different class always opens or joins a record of that class.
- Static world assumed: no motion model, no record deletion or ageing.
