"""Wraps semantic_pipeline.association.IncrementalAssociator. Subscribes to detections from all robots, publishes fused records.

Detections from different robots arrive out of time order, but the rule is order dependent. They are therefore held for
`reorder_window_s` and released in (t_s, robot, frame) order; a batch that still arrives after its slot was released is counted and
dropped (logged), never silently reordered. The window is NOT calibrated (needs the real network/compute latencies, INTERFACE.md item 3).
Released in order, the result equals the offline batch `associate()` exactly (tests/test_association.py).
"""
from dataclasses import fields

from langrobot_semantic import conversions as C


def load_params(node):
    from semantic_pipeline.association import AssocParams
    return AssocParams(**{f.name: node.declare_parameter(f.name, f.default).value for f in fields(AssocParams)})


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from langrobot_semantic_msgs.msg import DetectionArray, SemanticRecord, SemanticRecordArray
    from semantic_pipeline.association import IncrementalAssociator

    rclpy.init(args=args)
    n = Node("association_node")
    params = load_params(n)
    period = n.declare_parameter("reassociate_period_s", 1.0).value
    window = n.declare_parameter("reorder_window_s", 0.5).value
    inc, pending, state = IncrementalAssociator(params), [], {"newest": 0.0, "late": 0}
    pub = n.create_publisher(SemanticRecordArray, n.declare_parameter("records_topic", "/semantic/records").value, 10)

    def on_det(msg):
        for d in msg.detections:
            d = C.strip_for_association(C.detection_to_dict(d))
            pending.append(d)
            state["newest"] = max(state["newest"], d["t_s"])

    n.create_subscription(DetectionArray, n.declare_parameter("detections_topic", "/semantic/detections").value, on_det, 100)

    def tick():
        ready = sorted((d for d in pending if d["t_s"] <= state["newest"] - window),
                       key=lambda d: (d["t_s"], str(d["robot"]), d["frame_id"], d["detection_id"]))
        if not ready:
            return
        ids = {d["detection_id"] for d in ready}
        pending[:] = [d for d in pending if d["detection_id"] not in ids]
        try:
            inc.add(ready)
        except ValueError as e:                       # a straggler older than an already processed batch
            state["late"] += len(ready)
            n.get_logger().warn(f"dropped {len(ready)} late detections: {e} (total {state['late']})")
            return
        out = SemanticRecordArray()
        out.header.stamp = n.get_clock().now().to_msg()
        out.records = [C.fill_record(SemanticRecord(), r) for r in inc.records()]
        pub.publish(out)

    n.create_timer(period, tick)
    rclpy.spin(n)


if __name__ == "__main__":
    main()
