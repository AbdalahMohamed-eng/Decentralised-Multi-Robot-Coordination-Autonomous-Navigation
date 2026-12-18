"""Wraps semantic_pipeline.semantic_map.build_map: records detections, the latest records and the frame log, and writes one
`semantic_map/1` JSON file when it receives a stop message. The stop condition itself is INTERFACE.md item 2 (undefined)."""
import json
import math

from langrobot_semantic import conversions as C


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Empty
    from langrobot_semantic_msgs.msg import DetectionArray, FrameLog, SemanticRecordArray
    from semantic_pipeline.semantic_map import build_map

    rclpy.init(args=args)
    n = Node("map_recorder_node")
    out_path = n.declare_parameter("output_path", "").value
    run_id = n.declare_parameter("run_id", "").value
    spec = n.declare_parameter("spec_version", "metrics-spec/1.1").value
    if not out_path or not run_id:
        raise SystemExit("map_recorder_node: output_path and run_id are required")
    dets, records, frames = [], [], []

    n.create_subscription(DetectionArray, n.declare_parameter("detections_topic", "/semantic/detections").value,
                          lambda m: dets.extend(C.detection_to_dict(d) for d in m.detections), 100)

    def on_records(m):
        records[:] = [{"record_id": r.record_id, "class": r.class_name, "position": [r.position.x, r.position.y, r.position.z],
                       "yaw_rad": r.yaw_rad, "dimensions": [r.dimensions.x, r.dimensions.y, r.dimensions.z], "confidence": r.confidence,
                       "observed_by": list(r.observed_by), "last_observed_s": r.last_observed_s, "member_detections": list(r.member_detections)}
                      for r in m.records]

    n.create_subscription(SemanticRecordArray, n.declare_parameter("records_topic", "/semantic/records").value, on_records, 10)
    n.create_subscription(FrameLog, n.declare_parameter("frame_log_topic", "/semantic/frame_log").value, lambda m: frames.append(
        {"robot": m.robot, "frame_id": m.frame_id, "t_capture_s": m.t_capture_s,
         "t_done_s": None if math.isnan(m.t_done_s) else m.t_done_s, "dropped": m.dropped}), 100)

    def on_stop(_):
        doc = build_map({"run_id": run_id, "spec_version": spec, "simulation_only": True}, records, dets, frames)
        with open(out_path, "w") as fh:
            json.dump(doc, fh)
        n.get_logger().info(f"wrote {out_path}")
        rclpy.shutdown()

    n.create_subscription(Empty, n.declare_parameter("stop_topic", "/semantic/stop").value, on_stop, 1)
    rclpy.spin(n)


if __name__ == "__main__":
    main()
