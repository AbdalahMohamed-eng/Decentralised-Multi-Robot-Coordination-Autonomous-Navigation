"""Cross-robot (and cross-frame) association of 3D detections into object records.

Pure Python + numpy. No ROS. It receives DETECTION RECORDS ONLY (a list of dicts with the fields below) and returns
object records. It must never read the ground-truth inventory, the SDF, or anything from the evaluator; it imports
nothing from `semantic_eval` or `synthgen` (tests/test_isolation.py enforces this by parsing the source).

THE RULE (parameters in AssocParams, written up in offline/ASSOCIATION.md; defaults are fixed a priori, not tuned):

  Detections arrive in batches, one batch per (robot, frame). Each batch is processed in time order.
  1. Candidate: detection d may join record r iff
       a. same class (class_must_match);
       b. horizontal centre distance  |d - r|_xy  <=  tau(d, r) = max(tau_min_m, kappa * half_diag(r)) + eta * range(d)
          where half_diag(r) = 0.5*hypot(sx, sy) of the record's fused box and range(d) = |d.position - d.camera_position|;
       c. if both d and r are elongated (BEV aspect >= elongated_aspect), their headings differ <= yaw_gate_deg (mod 180);
       d. BEV sizes agree: for the sorted (long, short) sides, every ratio is within size_ratio_max;
       e. cannot-link: r holds no detection from the same (robot, frame) as d  (one object is seen once per frame).
  2. Within a batch, candidate pairs are taken greedily in ascending distance, each detection and each record once.
     An unassigned detection starts a new record.
  3. Fusion: confidence-weighted mean of position and dimensions; confidence-weighted circular mean of heading on the
     doubled angle (headings are mod 180); record confidence = 1 - prod(1 - c_i) (noisy-or), capped at 0.999.
  4. Merge pass (merge_records): after each batch, every record touched by the batch is compared with same-class
     neighbours; two records merge iff rules b (using min of the two gates, no range term), c, d hold and e holds for
     the union (no shared (robot, frame)). The younger record is absorbed by the older.
"""
import math
from dataclasses import dataclass

DET_FIELDS_REQUIRED = ("detection_id", "robot", "frame_id", "t_s", "class", "confidence", "position",
                       "yaw_rad", "dimensions", "camera_position")
DET_FIELDS_OPTIONAL = ("depth_est_m",)          # depth_ref_m is evaluation-only and is rejected here
CELL_M = 3.0


@dataclass(frozen=True)
class AssocParams:
    class_must_match: bool = True
    tau_min_m: float = 0.5
    kappa: float = 0.5
    eta: float = 0.05
    elongated_aspect: float = 1.2
    yaw_gate_deg: float = 45.0
    size_ratio_max: float = 2.0
    merge_records: bool = True
    conf_cap: float = 0.999


def _check(d):
    keys = set(d)
    missing = [k for k in DET_FIELDS_REQUIRED if k not in keys]
    extra = keys - set(DET_FIELDS_REQUIRED) - set(DET_FIELDS_OPTIONAL)
    if missing or extra:
        raise ValueError(f"detection {d.get('detection_id')!r}: missing {missing}, unexpected fields {sorted(extra)} "
                         "(association accepts detection records only; evaluation-only or ground-truth fields are refused)")


def _fold_deg(a, b):
    d = abs((a - b + math.pi) % (2 * math.pi) - math.pi)
    return math.degrees(min(d, math.pi - d))


def _sorted_sides(dims):
    a, b = max(dims[0], dims[1]), min(dims[0], dims[1])
    return a, b


class _Rec:
    __slots__ = ("idx", "cls", "w", "px", "py", "pz", "c2", "s2", "dx", "dy", "dz", "q", "members", "frames",
                 "robots", "last_t", "cell")

    def __init__(self, idx, cls):
        self.idx, self.cls = idx, cls
        self.w = self.px = self.py = self.pz = self.c2 = self.s2 = self.dx = self.dy = self.dz = 0.0
        self.q = 1.0
        self.members, self.frames, self.robots, self.last_t, self.cell = [], set(), set(), -1e18, None

    def add(self, d):
        w = max(float(d["confidence"]), 1e-3)
        self.w += w
        self.px += w * d["position"][0]; self.py += w * d["position"][1]; self.pz += w * d["position"][2]
        self.c2 += w * math.cos(2 * d["yaw_rad"]); self.s2 += w * math.sin(2 * d["yaw_rad"])
        self.dx += w * d["dimensions"][0]; self.dy += w * d["dimensions"][1]; self.dz += w * d["dimensions"][2]
        self.q *= 1.0 - min(max(float(d["confidence"]), 0.0), 1.0)
        self.members.append(d["detection_id"])
        self.frames.add((d["robot"], d["frame_id"]))
        self.robots.add(d["robot"])
        self.last_t = max(self.last_t, d["t_s"])

    def absorb(self, o):
        for a in ("w", "px", "py", "pz", "c2", "s2", "dx", "dy", "dz"):
            setattr(self, a, getattr(self, a) + getattr(o, a))
        self.q *= o.q
        self.members += o.members
        self.frames |= o.frames
        self.robots |= o.robots
        self.last_t = max(self.last_t, o.last_t)

    @property
    def pos(self):
        return (self.px / self.w, self.py / self.w, self.pz / self.w)

    @property
    def yaw(self):
        return 0.5 * math.atan2(self.s2, self.c2) if (self.c2 or self.s2) else 0.0

    @property
    def dims(self):
        return (self.dx / self.w, self.dy / self.w, self.dz / self.w)

    def half_diag(self):
        return 0.5 * math.hypot(self.dx / self.w, self.dy / self.w)


def _shape_ok(P, yaw_a, dims_a, yaw_b, dims_b):
    a1, b1 = _sorted_sides(dims_a)
    a2, b2 = _sorted_sides(dims_b)
    if max(a1 / a2, a2 / a1, b1 / b2, b2 / b1) > P.size_ratio_max:
        return False
    if (a1 / b1 >= P.elongated_aspect and a2 / b2 >= P.elongated_aspect and _fold_deg(yaw_a, yaw_b) > P.yaw_gate_deg):
        return False
    return True


class IncrementalAssociator:
    """The association rule as a stream. `add()` takes detections (any number, at least one whole (t_s, robot, frame_id) batch at a
    time) and `records()` returns the current records. Feeding the detections of a run in time order gives EXACTLY the records
    `associate()` gives for the whole list (tests/test_association.py); `associate()` is implemented on top of this class.
    A batch older than one already processed raises ValueError (the rule is order dependent; reorder upstream)."""

    def __init__(self, params=AssocParams()):
        self.P = params
        self.recs, self.grid, self.nxt, self.last_key = {}, {}, 0, None

    def _cell_of(self, r):
        x, y, _ = r.pos
        return (int(math.floor(x / CELL_M)), int(math.floor(y / CELL_M)))

    def _reindex(self, r):
        c = self._cell_of(r)
        if c != r.cell:
            if r.cell is not None:
                self.grid[(r.cls, r.cell)].discard(r.idx)
            self.grid.setdefault((r.cls, c), set()).add(r.idx)
            r.cell = c

    def _neighbours(self, cls, x, y):
        cx, cy = int(math.floor(x / CELL_M)), int(math.floor(y / CELL_M))
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                for k in self.grid.get((cls, (cx + i, cy + j)), ()):
                    yield self.recs[k]

    def add(self, detections):
        dets = list(detections)
        for d in dets:
            _check(d)
        dets.sort(key=lambda d: (d["t_s"], str(d["robot"]), d["frame_id"], d["detection_id"]))
        i = 0
        while i < len(dets):
            j = i
            key = (dets[i]["t_s"], dets[i]["robot"], dets[i]["frame_id"])
            while j < len(dets) and (dets[j]["t_s"], dets[j]["robot"], dets[j]["frame_id"]) == key:
                j += 1
            sk = (key[0], str(key[1]), key[2])
            if self.last_key is not None and sk < self.last_key:
                raise ValueError(f"batch {key} is older than an already processed batch; feed detections in time order")
            self.last_key = sk
            self._batch(dets[i:j])
            i = j
        return self

    def _batch(self, batch):
        P, recs, grid = self.P, self.recs, self.grid
        neighbours, reindex = self._neighbours, self._reindex
        cands = []
        for bi, d in enumerate(batch):
            rng = math.dist(d["position"], d["camera_position"])
            x, y = d["position"][0], d["position"][1]
            classes = [d["class"]] if P.class_must_match else sorted({r.cls for r in recs.values()})
            for cls in classes:
                for r in neighbours(cls, x, y):
                    if (d["robot"], d["frame_id"]) in r.frames:
                        continue
                    rx, ry, _ = r.pos
                    dist = math.hypot(x - rx, y - ry)
                    tau = max(P.tau_min_m, P.kappa * r.half_diag()) + P.eta * rng
                    if dist <= tau and _shape_ok(P, d["yaw_rad"], d["dimensions"], r.yaw, r.dims):
                        cands.append((dist, bi, r.idx))
        cands.sort()
        used_d, used_r, touched = set(), set(), set()
        for dist, bi, ri in cands:
            if bi in used_d or ri in used_r:
                continue
            used_d.add(bi); used_r.add(ri)
            recs[ri].add(batch[bi]); touched.add(ri)
        for bi, d in enumerate(batch):
            if bi in used_d:
                continue
            r = _Rec(self.nxt, d["class"]); self.nxt += 1
            r.add(d)
            recs[r.idx] = r
            touched.add(r.idx)
        for ri in touched:
            reindex(recs[ri])
        if P.merge_records:
            for ri in sorted(touched):
                if ri not in recs:
                    continue
                r = recs[ri]
                for o in sorted(neighbours(r.cls, r.pos[0], r.pos[1]), key=lambda q: q.idx):
                    if o.idx == r.idx or o.idx not in recs or r.idx not in recs or (r.frames & o.frames):
                        continue
                    tau = min(max(P.tau_min_m, P.kappa * r.half_diag()), max(P.tau_min_m, P.kappa * o.half_diag()))
                    if (math.hypot(r.pos[0] - o.pos[0], r.pos[1] - o.pos[1]) <= tau
                            and _shape_ok(P, r.yaw, r.dims, o.yaw, o.dims)):
                        keep, gone = (r, o) if r.idx < o.idx else (o, r)
                        keep.absorb(gone)
                        grid[(gone.cls, gone.cell)].discard(gone.idx)
                        del recs[gone.idx]
                        reindex(keep)
                        r = keep

    def records(self):
        out = []
        for n, r in enumerate(sorted(self.recs.values(), key=lambda q: q.idx)):
            out.append({
                "record_id": f"rec_{n:05d}", "class": r.cls, "position": [float(v) for v in r.pos], "yaw_rad": float(r.yaw),
                "dimensions": [float(v) for v in r.dims], "confidence": float(min(1.0 - r.q, self.P.conf_cap)),
                "observed_by": sorted(r.robots), "last_observed_s": float(r.last_t), "member_detections": list(r.members),
            })
        return out


def associate(detections, params=AssocParams()):
    """detections: iterable of detection dicts. Returns a list of record dicts (semantic_map/1 `records`)."""
    return IncrementalAssociator(params).add(detections).records()


def identity_associate(detections):
    """Baseline for tests: every detection becomes its own record (no association at all)."""
    out = []
    for n, d in enumerate(sorted(detections, key=lambda d: d["detection_id"])):
        _check(d)
        out.append({"record_id": f"rec_{n:05d}", "class": d["class"], "position": list(d["position"]), "yaw_rad": d["yaw_rad"],
                    "dimensions": list(d["dimensions"]), "confidence": min(max(d["confidence"], 0.0), 1.0),
                    "observed_by": [d["robot"]], "last_observed_s": d["t_s"], "member_detections": [d["detection_id"]]})
    return out
