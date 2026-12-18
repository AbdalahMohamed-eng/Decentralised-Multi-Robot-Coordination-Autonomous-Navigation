"""Wraps semantic_pipeline.association.associate. Subscribes to detections from all robots, publishes fused records.

Re-associates the whole buffer every `reassociate_period_s` (the pure-Python module is batch-oriented; this is deterministic and
identical to the offline pipeline, but its cost grows with the run. An incremental API is a possible later change and would
need re-running the sensitivity study).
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
    from semantic_pipeline.association import associate

    rclpy.init(args=args)
    n = Node("association_node")
    params = load_params(n)
    period = n.declare_parameter("reassociate_period_s", 1.0).value
    buf = []
    pub = n.create_publisher(SemanticRecordArray, n.declare_parameter("records_topic", "/semantic/records").value, 10)

    def on_det(msg):
        buf.extend(C.strip_for_association(C.detection_to_dict(d)) for d in msg.detections)

    n.create_subscription(DetectionArray, n.declare_parameter("detections_topic", "/semantic/detections").value, on_det, 100)

    def tick():
        if not buf:
            return
        out = SemanticRecordArray()
        out.header.stamp = n.get_clock().now().to_msg()
        out.records = [C.fill_record(SemanticRecord(), r) for r in associate(list(buf), params)]
        pub.publish(out)

    n.create_timer(period, tick)
    rclpy.spin(n)


if __name__ == "__main__":
    main()
