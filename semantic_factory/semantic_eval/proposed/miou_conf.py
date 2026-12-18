"""Proposed amendment A2: mIoU over records with confidence >= tau (the frozen mIoU uses every record). Reuses the frozen function."""
from semantic_eval.metrics import semantic_miou

TAU_PROPOSED = 0.5   # chosen a priori ("more likely than not"), NOT searched; the curve for other values is in offline/REPORT.md


def semantic_miou_conf(gt, records, tau=TAU_PROPOSED):
    kept = [r for r in records if r["confidence"] >= tau]
    out = semantic_miou(gt, kept)
    out["confidence_threshold"] = tau
    out["records_kept"], out["records_total"] = len(kept), len(records)
    return out
