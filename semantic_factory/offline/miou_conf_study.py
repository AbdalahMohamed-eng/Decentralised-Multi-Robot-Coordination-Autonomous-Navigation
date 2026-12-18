"""mIoU with and without a confidence cut, on the moderate preset and the false-positive axis. SYNTHETIC."""
import json
import os
from dataclasses import replace

from offline.pipeline import INV_PATH, ROOT, run_pipeline
from offline.sweep import PRESETS
from semantic_eval.loaders import load_inventory
from semantic_eval.proposed.miou_conf import semantic_miou_conf
from synthgen.generator import SynthConfig, load_inventory_raw

TAUS = (0.0, 0.5, 0.7, 0.9)


def row(cfg, inv, raw):
    out = run_pipeline(cfg, inv=inv, inv_raw=raw)
    return {str(t): semantic_miou_conf(inv["objects"], out["records"], t)["mIoU"] for t in TAUS} | {"mAP25": out["result"]["metrics"]["detection"]["iou0.25"]["mAP"]}


def main():
    inv, raw = load_inventory(INV_PATH), load_inventory_raw(INV_PATH)
    res = {}
    for name, kw in PRESETS.items():
        res[f"7r/{name}"] = [row(SynthConfig(n_robots=7, seed=s, **kw), inv, raw) for s in (0, 1, 2)]
    for fp in (0.5, 1, 2, 4):
        res[f"7r/fp{fp}"] = [row(SynthConfig(n_robots=7, seed=s, fp_per_frame=fp), inv, raw) for s in (0, 1, 2)]
    avg = {k: {m: sum(r[m] for r in v) / len(v) for m in v[0]} for k, v in res.items()}
    json.dump({"label": "SYNTHETIC: not a result about the real system", "tau_values": TAUS, "mean_of_3_seeds": avg},
              open(os.path.join(ROOT, "offline", "results", "miou_conf.json"), "w"), indent=1)
    print("%-10s" % "case", *["tau=%.1f" % t for t in TAUS], "mAP25")
    for k, v in avg.items():
        print("%-10s" % k, *["%.3f" % v[str(t)] for t in TAUS], "%.3f" % v["mAP25"])


if __name__ == "__main__":
    main()
