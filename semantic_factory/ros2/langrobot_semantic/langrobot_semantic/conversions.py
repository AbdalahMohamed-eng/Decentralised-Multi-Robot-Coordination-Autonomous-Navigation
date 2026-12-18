"""Message <-> dict conversion, duck-typed so it is testable without ROS (tests use SimpleNamespace)."""
import math

_NAN = float("nan")


def _f(x):
    return None if x is None or (isinstance(x, float) and math.isnan(x)) else float(x)


def detection_to_dict(m):
    d = {"detection_id": m.detection_id, "robot": m.robot, "frame_id": int(m.frame_id), "t_s": float(m.t_s), "class": m.class_name,
         "confidence": float(m.confidence), "position": [m.position.x, m.position.y, m.position.z], "yaw_rad": float(m.yaw_rad),
         "dimensions": [m.dimensions.x, m.dimensions.y, m.dimensions.z],
         "camera_position": [m.camera_position.x, m.camera_position.y, m.camera_position.z]}
    de, dr = _f(m.depth_est_m), _f(m.depth_ref_m)
    if de is not None:
        d["depth_est_m"] = de
    if dr is not None:
        d["depth_ref_m"] = dr
    return d


def strip_for_association(d):
    """depth_ref_m is for the evaluator only; association must not receive it (associate() raises on it)."""
    return {k: v for k, v in d.items() if k != "depth_ref_m"}


def fill_detection(msg, d):
    msg.detection_id, msg.robot, msg.frame_id, msg.t_s = d["detection_id"], d["robot"], d["frame_id"], d["t_s"]
    msg.class_name, msg.confidence, msg.yaw_rad = d["class"], d["confidence"], d["yaw_rad"]
    msg.position.x, msg.position.y, msg.position.z = d["position"]
    msg.dimensions.x, msg.dimensions.y, msg.dimensions.z = d["dimensions"]
    msg.camera_position.x, msg.camera_position.y, msg.camera_position.z = d["camera_position"]
    msg.depth_est_m = d.get("depth_est_m", _NAN) if d.get("depth_est_m") is not None else _NAN
    msg.depth_ref_m = d.get("depth_ref_m", _NAN) if d.get("depth_ref_m") is not None else _NAN
    return msg


def fill_record(msg, r):
    msg.record_id, msg.class_name, msg.yaw_rad, msg.confidence = int(r["record_id"]), r["class"], float(r["yaw_rad"]), float(r["confidence"])
    msg.position.x, msg.position.y, msg.position.z = r["position"]
    msg.dimensions.x, msg.dimensions.y, msg.dimensions.z = r["dimensions"]
    msg.observed_by, msg.last_observed_s = list(r["observed_by"]), float(r["last_observed_s"])
    msg.member_detections = list(r["member_detections"])
    return msg
