"""Assemble a `semantic_map/1` document (METRICS.md section 8). Shared by the offline pipeline and the ROS recorder node."""


def build_map(run, records, detections=None, frame_log=None):
    m = {"schema": "semantic_map/1", "run": dict(run), "records": list(records)}
    if detections is not None:
        m["detections"] = list(detections)
    if frame_log is not None:
        m["frame_log"] = frame_log
    return m
