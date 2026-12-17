"""Synthetic semantic maps for TESTING THE EVALUATOR ONLY. They are built from the inventory on purpose (the evaluator
is the one component allowed to read ground truth). Nothing here is a result, and nothing here may be used by the
detection or association code."""
import copy


def run_header(n_robots=1, depth="sim_metric"):
    return {"configuration": f"synthetic_{n_robots}", "n_robots": n_robots, "depth_source": depth, "simulation_only": True,
            "association_rule": "synthetic: oracle"}


def perfect_map(inv, robots=("R1",), depth="sim_metric"):
    records, dets = [], []
    for o in inv["objects"]:
        members = []
        for rb in robots:
            did = f"d_{rb}_{o['id']}"
            x, y, z = o["position"]
            dets.append({"detection_id": did, "robot": rb, "frame_id": 1, "t_s": 1.0, "class": o["class"],
                         "confidence": 0.9, "position": [x, y, z], "yaw_rad": o["yaw_rad"], "dimensions": list(o["dimensions"]),
                         "camera_position": [x - 5.0, y, 0.3]})
            members.append(did)
        records.append({"record_id": f"rec_{o['id']}", "class": o["class"], "position": list(o["position"]),
                        "yaw_rad": o["yaw_rad"], "dimensions": list(o["dimensions"]), "confidence": 0.9,
                        "observed_by": list(robots), "last_observed_s": 1.0, "member_detections": members})
    return {"schema": "semantic_map/1", "run": run_header(len(robots), depth), "records": records, "detections": dets}


def clone(m):
    return copy.deepcopy(m)
