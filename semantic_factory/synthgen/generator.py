"""Synthetic detection generator. It READS GROUND TRUTH (the factory inventory) and nothing downstream may.

Output is SYNTHETIC: it exercises the association module and the evaluator against known truth. It is not a result about
any real detector, depth sensor, robot, exploration run or configuration. The robot "tours" below are fixtures, NOT the
LiDAR study's start poses or trajectories (INTERFACE.md items 1-3 are still unknown).

Pipeline per robot and frame: camera pose from the tour -> objects whose centre is in the field of view, in range and
not occluded by another tall object -> miss / noise / class confusion / depth model -> detection record. False positives
are added per frame. A side-channel `truth` (detection_id -> true object id or None) is returned for the tests and is never
part of the detection records.
"""
import json
import math
from dataclasses import dataclass, field, replace

import numpy as np

CLASSES = ("machine", "rack", "pallet", "door", "forklift", "workbench", "barrier", "obstacle")


@dataclass(frozen=True)
class SynthConfig:
    n_robots: int = 2
    depth_mode: str = "sim_metric"        # "sim_metric" | "monocular_relative"
    seed: int = 0
    # schedule / camera
    rate_hz: float = 2.0
    speed_mps: float = 0.5
    tour_loops: float = 1.0               # how many times each tour is driven (out-and-back counts as one loop)
    hfov_deg: float = 80.0
    max_range_m: float = 9.0
    min_range_m: float = 0.8
    cam_height_m: float = 0.25
    sweep_deg: float = 50.0               # camera yaw sweeps +-sweep_deg about the heading
    sweep_period_s: float = 8.0
    # noise (all default to 0 = perfect detections)
    pos_sigma_m: float = 0.0              # isotropic 3D Gaussian on the object centre, metres
    bearing_sigma_deg: float = 0.0        # Gaussian on azimuth and elevation of the viewing ray, degrees
    yaw_sigma_deg: float = 0.0            # Gaussian on the estimated box heading, degrees
    dim_sigma_frac: float = 0.0           # multiplicative Gaussian on each box dimension
    range_sigma_frac: float = 0.0         # sim_metric depth: Gaussian on range, fraction of range
    miss_rate: float = 0.0                # probability that a visible object yields no detection
    fp_per_frame: float = 0.0             # Poisson mean of false positives per processed frame
    fp_conf_mean: float = 0.4
    confusion_rate: float = 0.0           # probability that a detection carries the wrong class
    confusion_matrix: dict = field(default=None, hash=False, compare=False)   # class -> {class: weight}; None = uniform over the other 7
    # monocular depth: range scaled by s = bias * exp(robot_offset + frame_noise)
    mono_scale_bias: float = 1.0
    mono_scale_sigma: float = 0.0         # per-(robot, frame) log-normal sigma
    mono_robot_sigma: float = 0.0         # per-robot persistent log-normal sigma
    # compute model: single-worker detector, a frame that arrives while it is busy is dropped (and logged)
    service_time_s: float = 0.1
    drop_prob: float = 0.0


@dataclass
class SynthRun:
    detections: list
    frame_log: dict
    truth: dict                  # detection_id -> {"gt": object id or None, "kind": "tp"|"confused"|"fp"}
    meta: dict
    cameras: dict                # (robot, frame_id) -> (x, y, z, heading)


def load_inventory_raw(path):
    with open(path) as fh:
        return json.load(fh)


# Fixtures: lanes that the world generator keeps clear. NOT the LiDAR study's poses.
DEFAULT_TOURS = [
    [(1.2, 1.5), (1.2, 28.5)],                      # R1 loading-bay lane
    [(12.0, 7.0), (23.5, 7.0), (24.5, 7.7), (36.0, 7.7)],   # R2 rack aisle 1, dog-leg between two floor pallets
    [(12.0, 12.9), (36.0, 12.9)],                   # R3 rack aisle 2
    [(12.0, 19.7), (36.0, 19.7)],                   # R4 main walkway
    [(12.0, 1.8), (36.0, 1.8)],                     # R5 south walkway
    [(12.0, 25.4), (47.0, 25.4)],                   # R6 machine apron, in front of the barrier rails
    [(38.6, 11.0), (46.2, 11.0)],                   # R7 assembly, between benches and clutter
]


def route_pose(path, s):
    """Position and heading after travelling arc length s along an out-and-back polyline."""
    seg = [math.dist(path[i], path[i + 1]) for i in range(len(path) - 1)]
    L = sum(seg)
    s = s % (2 * L)
    back = s > L
    if back:
        s = 2 * L - s
    for i, l in enumerate(seg):
        if s <= l or i == len(seg) - 1:
            a, b = path[i], path[i + 1]
            f = min(s / l, 1.0)
            h = math.atan2(b[1] - a[1], b[0] - a[0]) + (math.pi if back else 0.0)
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), h
        s -= l


class _World:
    def __init__(self, inv):
        o = inv["objects"]
        self.ids = [x["id"] for x in o]
        self.cls = [x["class"] for x in o]
        self.c = np.array([x["position"] for x in o], dtype=float)
        self.yaw = np.array([x["yaw_rad"] for x in o], dtype=float)
        self.d = np.array([x["dimensions"] for x in o], dtype=float)
        self.zones = [x["zone"] for x in o]

    def blocked(self, cam_xy, targets, cam_h):
        """Boolean per target: is the segment camera -> target centre blocked by another object taller than the camera?"""
        n = len(self.ids)
        tall = self.d[:, 2] > cam_h
        out = np.zeros(len(targets), dtype=bool)
        cs, sn = np.cos(self.yaw), np.sin(self.yaw)
        # camera and target in every object's frame: shape (n,)
        cx = (cam_xy[0] - self.c[:, 0]) * cs + (cam_xy[1] - self.c[:, 1]) * sn
        cy = -(cam_xy[0] - self.c[:, 0]) * sn + (cam_xy[1] - self.c[:, 1]) * cs
        hx, hy = self.d[:, 0] / 2, self.d[:, 1] / 2
        for k, t in enumerate(targets):
            tx = (self.c[t, 0] - self.c[:, 0]) * cs + (self.c[t, 1] - self.c[:, 1]) * sn
            ty = -(self.c[t, 0] - self.c[:, 0]) * sn + (self.c[t, 1] - self.c[:, 1]) * cs
            dx, dy = tx - cx, ty - cy
            tmin, tmax = np.zeros(n), np.ones(n)
            ok = np.ones(n, dtype=bool)
            for p0, dd, h in ((cx, dx, hx), (cy, dy, hy)):
                par = np.abs(dd) < 1e-12
                ok &= ~(par & (np.abs(p0) > h))
                with np.errstate(divide="ignore", invalid="ignore"):
                    t1, t2 = (-h - p0) / dd, (h - p0) / dd
                lo, hi = np.minimum(t1, t2), np.maximum(t1, t2)
                tmin = np.where(par, tmin, np.maximum(tmin, lo))
                tmax = np.where(par, tmax, np.minimum(tmax, hi))
            hit = ok & (tmin < tmax) & tall
            hit[t] = False
            out[k] = bool(hit.any())
        return out


def surface_range(cam, centre, yaw, dims):
    """Range along the ray cam -> object centre to the first face of the (yaw-only) box: what a depth sensor sees."""
    c, sn = math.cos(yaw), math.sin(yaw)
    d = np.asarray(centre, dtype=float) - np.asarray(cam, dtype=float)
    o = np.array([(cam[0] - centre[0]) * c + (cam[1] - centre[1]) * sn, -(cam[0] - centre[0]) * sn + (cam[1] - centre[1]) * c, cam[2] - centre[2]])
    dl = np.array([d[0] * c + d[1] * sn, -d[0] * sn + d[1] * c, d[2]])
    lo, hi = 0.0, 1.0
    for k in range(3):
        h = dims[k] / 2
        if abs(dl[k]) < 1e-12:
            if abs(o[k]) > h:
                return float(np.linalg.norm(d))
            continue
        t1, t2 = (-h - o[k]) / dl[k], (h - o[k]) / dl[k]
        lo, hi = max(lo, min(t1, t2)), min(hi, max(t1, t2))
    return float(lo * np.linalg.norm(d)) if lo < hi else float(np.linalg.norm(d))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def generate(inv, cfg: SynthConfig, tours=None) -> SynthRun:
    rng = np.random.default_rng(cfg.seed)
    W = _World(inv)
    tours = tours or DEFAULT_TOURS
    assert 1 <= cfg.n_robots <= len(tours)
    mean_dims = {c: np.mean([W.d[i] for i in range(len(W.ids)) if W.cls[i] == c], axis=0) for c in CLASSES}
    robots = [f"R{i + 1}" for i in range(cfg.n_robots)]
    robot_off = {r: rng.normal(0.0, cfg.mono_robot_sigma) if cfg.depth_mode == "monocular_relative" else 0.0 for r in robots}
    period = 1.0 / cfg.rate_hz
    dets, truth, frames, cameras = [], {}, [], {}
    opp = 0
    for ri, r in enumerate(robots):
        path = tours[ri]
        L = sum(math.dist(path[i], path[i + 1]) for i in range(len(path) - 1))
        n_frames = int(2 * L * cfg.tour_loops / cfg.speed_mps * cfg.rate_hz)
        busy_until = -1.0
        for f in range(n_frames):
            t = f * period
            x, y, h = route_pose(path, cfg.speed_mps * t)
            cam_yaw = h + math.radians(cfg.sweep_deg) * math.sin(2 * math.pi * t / cfg.sweep_period_s + ri)
            cameras[(r, f)] = (x, y, cfg.cam_height_m, cam_yaw)
            dropped = t < busy_until or rng.random() < cfg.drop_prob
            if dropped:
                frames.append({"robot": r, "frame_id": f, "t_capture_s": t, "t_done_s": None, "processed": False})
                continue
            t_done = t + cfg.service_time_s
            busy_until = t_done
            frames.append({"robot": r, "frame_id": f, "t_capture_s": t, "t_done_s": t_done, "processed": True})
            cam = np.array([x, y, cfg.cam_height_m])
            dxy = W.c[:, :2] - cam[:2]
            rng_xy = np.hypot(dxy[:, 0], dxy[:, 1])
            ang = np.abs((np.arctan2(dxy[:, 1], dxy[:, 0]) - cam_yaw + math.pi) % (2 * math.pi) - math.pi)
            cand = np.where((ang <= math.radians(cfg.hfov_deg) / 2) & (rng_xy >= cfg.min_range_m) & (rng_xy <= cfg.max_range_m))[0]
            if len(cand):
                vis = cand[~W.blocked((x, y), cand, cfg.cam_height_m)]
            else:
                vis = cand
            opp += len(vis)
            if cfg.depth_mode == "monocular_relative":
                s_frame = cfg.mono_scale_bias * math.exp(robot_off[r] + rng.normal(0.0, cfg.mono_scale_sigma))
            else:
                s_frame = 1.0
            k = 0
            for i in vis:
                if rng.random() < cfg.miss_rate:
                    continue
                p_true = W.c[i]
                r_true = float(np.linalg.norm(p_true - cam))
                p = p_true + rng.normal(0.0, cfg.pos_sigma_m, 3)
                v = p - cam
                rr = float(np.linalg.norm(v))
                az = math.atan2(v[1], v[0]) + math.radians(rng.normal(0.0, cfg.bearing_sigma_deg))
                el = math.asin(max(-1.0, min(1.0, v[2] / rr))) + math.radians(rng.normal(0.0, cfg.bearing_sigma_deg))
                if cfg.depth_mode == "sim_metric":
                    rr *= 1.0 + rng.normal(0.0, cfg.range_sigma_frac)
                    s_obj = 1.0
                else:
                    rr *= s_frame
                    s_obj = s_frame
                rr = max(rr, 0.05)
                ph = cam + rr * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
                depth_ref = max(surface_range(cam, p_true, W.yaw[i], W.d[i]), 0.05)      # sensor range to the observed face
                depth_est = depth_ref * rr / max(r_true, 1e-9)                          # same ratio the box centre suffered
                dims = np.maximum(W.d[i] * (1.0 + rng.normal(0.0, cfg.dim_sigma_frac, 3)) * s_obj, 0.05)
                yaw = float(W.yaw[i] + math.radians(rng.normal(0.0, cfg.yaw_sigma_deg)))
                cls, kind = W.cls[i], "tp"
                if rng.random() < cfg.confusion_rate:
                    w = (cfg.confusion_matrix or {}).get(cls) or {c: 1.0 for c in CLASSES if c != cls}
                    names = [c for c in w if c != cls]
                    pr = np.array([w[c] for c in names], dtype=float)
                    cls, kind = names[int(rng.choice(len(names), p=pr / pr.sum()))], "confused"
                conf = float(np.clip(rng.normal(0.8 if kind == "tp" else 0.55, 0.10 if kind == "tp" else 0.15), 0.05, 0.99))
                did = f"{r}_f{f:04d}_{k:02d}"; k += 1
                dets.append({"detection_id": did, "robot": r, "frame_id": f, "t_s": t, "class": cls, "confidence": conf,
                             "position": [float(a) for a in ph], "yaw_rad": yaw, "dimensions": [float(a) for a in dims],
                             "camera_position": [float(a) for a in cam], "depth_est_m": float(depth_est), "depth_ref_m": float(depth_ref)})
                truth[did] = {"gt": W.ids[i], "kind": kind}
            for _ in range(int(rng.poisson(cfg.fp_per_frame))):
                cls = CLASSES[int(rng.integers(len(CLASSES)))]
                a = cam_yaw + math.radians(rng.uniform(-cfg.hfov_deg / 2, cfg.hfov_deg / 2))
                rr = rng.uniform(2.0, cfg.max_range_m)
                ph = [x + rr * math.cos(a), y + rr * math.sin(a), float(rng.uniform(0.3, 1.5))]
                conf = float(np.clip(rng.normal(cfg.fp_conf_mean, 0.15), 0.05, 0.99))
                did = f"{r}_f{f:04d}_{k:02d}"; k += 1
                dets.append({"detection_id": did, "robot": r, "frame_id": f, "t_s": t, "class": cls, "confidence": conf,
                             "position": ph, "yaw_rad": float(rng.uniform(0, math.pi)),
                             "dimensions": [float(a) for a in mean_dims[cls]], "camera_position": [float(a) for a in cam],
                             "depth_est_m": float(rr), "depth_ref_m": float(rr / (s_frame if cfg.depth_mode == "monocular_relative" else 1.0))})
                truth[did] = {"gt": None, "kind": "fp"}
    return SynthRun(
        detections=dets,
        frame_log={"target_rate_hz": cfg.rate_hz, "frames": frames},
        truth=truth,
        meta={"label": "SYNTHETIC: not a result about the real system", "config": cfg.__dict__ | {"confusion_matrix": None},
              "visible_object_frames": opp, "n_frames": len(frames), "n_processed": sum(f["processed"] for f in frames)},
        cameras=cameras,
    )


def with_(cfg, **kw):
    return replace(cfg, **kw)
