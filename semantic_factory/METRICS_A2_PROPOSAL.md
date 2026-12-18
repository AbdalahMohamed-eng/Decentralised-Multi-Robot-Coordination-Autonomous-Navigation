# Proposed amendment A2 — confidence-cut mIoU (NOT part of any spec; awaiting owner decision)

`metrics-spec/1.1` is unchanged and still frozen. Nothing in `evaluate()` uses this. The code is `semantic_eval/proposed/miou_conf.py`
(it calls the frozen `semantic_miou` on the records with `confidence >= tau`); the study is `offline/miou_conf_study.py`,
data `offline/results/miou_conf.json`. **SYNTHETIC: not a result about the real system.**

**Problem.** The frozen mIoU rasterises every record, with no confidence cut. 7 robots, 3 seeds: clean mIoU 0.896; `moderate` preset
(0.1 m, 1°, 0.5 FP/frame …) mIoU **0.102** while mAP@0.25 is 0.859.

| case | τ=0 (frozen) | τ=0.5 | τ=0.7 | τ=0.9 | mAP@0.25 |
|---|---|---|---|---|---|
| clean | 0.896 | 0.896 | 0.896 | 0.896 | 0.898 |
| moderate | 0.102 | 0.193 | 0.397 | 0.680 | 0.859 |
| harsh | 0.045 | 0.079 | 0.154 | 0.335 | 0.509 |
| 0.5 FP/frame | 0.149 | 0.320 | 0.648 | 0.857 | 0.900 |
| 1 FP/frame | 0.091 | 0.211 | 0.499 | 0.857 | 0.899 |
| 2 FP/frame | 0.058 | 0.128 | 0.307 | 0.781 | 0.898 |
| 4 FP/frame | 0.040 | 0.073 | 0.166 | 0.564 | 0.898 |

**What this does and does not show.** A cut helps, but how much depends entirely on how the *false-positive confidences sit
relative to the true ones*. Here false positives have mean confidence 0.4 (a generator default I chose, not a measurement), and a
record's confidence is a noisy-or over its members, so objects seen many times reach ≈1. The best τ in this table (0.9) is simply the
one that separates my invented distributions; **no τ can be justified without the real detector's confidence distribution.**
I therefore do not propose a value of τ.

**Proposal (if approved).** Spec 1.2 reports *both*: the frozen mIoU (τ = 0, unchanged) and `mIoU@τ`, with τ fixed **once**, before any
study run, from the real detector's confidence on held-out data, and logged. Until then mIoU should be read together with `precision`
and never as a stand-alone quality figure. If you do not want a new spec version, the alternative is a one-line caveat in the study
report; say which.
