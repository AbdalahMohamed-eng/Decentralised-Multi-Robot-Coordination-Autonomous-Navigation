"""Per-robot detector. No model is chosen: `detector_plugin` and `depth_plugin` are "module:Class" parameters.

Pipeline per tick (rate_hz; a tick that arrives while the previous one is still running is DROPPED and logged in the frame log):
  rgb -> plugin.detect -> (class, confidence, pixel mask)
  range image (plugin, metres ALONG THE VIEWING RAY) -> back-project the mask pixels with the camera intrinsics and
  T_map<-camera (TF) -> semantic_pipeline.backproject.oriented_box_from_points -> Detection message.
`depth_est_m` = range to the box's front surface along the centre ray as estimated; `depth_ref_m` is filled only if the depth plugin
has an independent reference range (simulated depth sensor); otherwise NaN. These are RANGES, not z-depths (METRICS.md 1.1).
KNOWN GAP: rclpy.spin() is single-threaded, so `busy` can never be seen as True and no frame would be logged as dropped; a real
run needs a MultiThreadedExecutor with the timer in its own callback group (not done: it cannot be tested here).
Everything that is not known yet (INTERFACE.md items 1, 3, 5) is a required parameter; the node exits if one is empty.
"""
import importlib

REQUIRED = ("robot", "detector_plugin", "depth_plugin", "depth_mode", "camera_optical_frame", "image_topic", "camera_info_topic")


def load_plugin(spec):
    mod, _, cls = spec.partition(":")
    return getattr(importlib.import_module(mod), cls)()


def main(args=None):
    import math
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformListener
    from cv_bridge import CvBridge
    from langrobot_semantic_msgs.msg import Detection, DetectionArray, FrameLog
    from semantic_pipeline.backproject import intrinsics, backproject, oriented_box_from_points
    from langrobot_semantic import conversions as C

    rclpy.init(args=args)
    n = Node("detector_node")
    P = {k: n.declare_parameter(k, "").value for k in REQUIRED}
    P["depth_topic"] = n.declare_parameter("depth_topic", "").value
    missing = [k for k in REQUIRED if not P[k]]
    if missing or P["depth_mode"] not in ("sim_metric", "monocular_relative"):
        raise SystemExit(f"detector_node: required parameters missing/invalid: {missing or 'depth_mode'} (see INTERFACE.md)")
    rate = n.declare_parameter("rate_hz", 0.0).value
    if rate <= 0:
        raise SystemExit("detector_node: rate_hz is required (INTERFACE.md items 3, 5)")
    map_frame = n.declare_parameter("map_frame", "map").value
    min_pts = n.declare_parameter("min_mask_points", 5).value
    detector, depth = load_plugin(P["detector_plugin"]), load_plugin(P["depth_plugin"])
    tfbuf = Buffer(); TransformListener(tfbuf, n)
    bridge, state = CvBridge(), {"rgb": None, "depth": None, "K": None, "frame": 0, "busy": False}
    pub = n.create_publisher(DetectionArray, n.declare_parameter("detections_topic", "/semantic/detections").value, 10)
    logp = n.create_publisher(FrameLog, n.declare_parameter("frame_log_topic", "/semantic/frame_log").value, 10)
    n.create_subscription(Image, P["image_topic"], lambda m: state.update(rgb=m), 1)
    if P["depth_topic"]:
        n.create_subscription(Image, P["depth_topic"], lambda m: state.update(depth=m), 1)
    n.create_subscription(CameraInfo, P["camera_info_topic"], lambda m: state.update(K=intrinsics(m.k[0], m.k[4], m.k[2], m.k[5])), 1)

    def T_map_cam():
        t = tfbuf.lookup_transform(map_frame, P["camera_optical_frame"], rclpy.time.Time())
        q, tr = t.transform.rotation, t.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [tr.x, tr.y, tr.z]
        return T

    def tick():
        f = state["frame"]; state["frame"] += 1
        now = n.get_clock().now().nanoseconds * 1e-9
        log = FrameLog(robot=P["robot"], frame_id=f, t_capture_s=now, t_done_s=float("nan"), dropped=False)
        if state["busy"] or state["rgb"] is None or state["K"] is None:
            log.dropped = True
            logp.publish(log)
            return
        state["busy"] = True
        try:
            rgb = bridge.imgmsg_to_cv2(state["rgb"], "rgb8")
            T = T_map_cam()
            cam = T[:3, 3]
            rng = depth.range_image(rgb, state["depth"])           # HxW metres along the viewing ray
            K = state["K"]
            out = DetectionArray(); out.header.stamp = state["rgb"].header.stamp
            for i, (cls, conf, mask) in enumerate(detector.detect(rgb)):
                v, u = np.nonzero(mask)
                r = rng[v, u]
                ok = np.isfinite(r) & (r > 0)
                if ok.sum() < min_pts:
                    continue
                uv = np.stack([u[ok], v[ok]], axis=1).astype(float)
                # range -> z-depth for back-projection: z = r / |K^-1 [u v 1]|
                ray = np.stack([(uv[:, 0] - K[0, 2]) / K[0, 0], (uv[:, 1] - K[1, 2]) / K[1, 1], np.ones(len(uv))], axis=1)
                pts = backproject(uv, r[ok] / np.linalg.norm(ray, axis=1), K, T)
                box = oriented_box_from_points(pts, min_pts)
                if box is None:
                    continue
                cx, cy, cz, yaw, sx, sy, sz = box
                d = {"detection_id": f"{P['robot']}-{f}-{i}", "robot": P["robot"], "frame_id": f, "t_s": now, "class": cls,
                     "confidence": float(conf), "position": [cx, cy, cz], "yaw_rad": yaw % math.pi, "dimensions": [sx, sy, sz],
                     "camera_position": [float(c) for c in cam], "depth_est_m": float(np.median(r[ok]))}
                ref = getattr(depth, "reference_range", None)
                if ref is not None:
                    d["depth_ref_m"] = float(ref(rgb, state["depth"], mask))
                out.detections.append(C.fill_detection(Detection(), d))
            pub.publish(out)
            log.t_done_s = n.get_clock().now().nanoseconds * 1e-9
        finally:
            state["busy"] = False
            logp.publish(log)

    n.create_timer(1.0 / rate, tick)
    rclpy.spin(n)


if __name__ == "__main__":
    main()
