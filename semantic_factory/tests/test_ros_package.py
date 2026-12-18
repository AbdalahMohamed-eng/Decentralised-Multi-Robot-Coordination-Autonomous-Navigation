"""Static checks of ros2/ (no ROS installed). Nothing here runs a node."""
import ast
import os
import re
import sys
from dataclasses import fields
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.path.join(ROOT, "ros2", "langrobot_semantic")
sys.path.insert(0, PKG)

from semantic_pipeline.association import AssocParams, associate  # noqa: E402
from langrobot_semantic import conversions as C  # noqa: E402


def _yaml_section(text, name):
    out, cur = {}, None
    for ln in text.splitlines():
        if not ln.strip() or ln.lstrip().startswith("#"):
            continue
        if re.match(r"^\S.*:\s*$", ln):
            cur = ln.strip()[:-1]
            continue
        m = re.match(r"^\s{4}([A-Za-z_]+):\s*(.*?)\s*(#.*)?$", ln)
        if cur == name and m:
            out[m.group(1)] = m.group(2)
    return out


def _val(s):
    if s in ("true", "false"):
        return s == "true"
    try:
        return float(s)
    except ValueError:
        return s.strip('"')


def test_association_parameters_equal_python_defaults():
    p = _yaml_section(open(os.path.join(PKG, "config", "semantic.yaml")).read(), "association_node")
    for f in fields(AssocParams):
        assert f.name in p, f.name
        assert _val(p[f.name]) == f.default, (f.name, p[f.name], f.default)


def test_entry_points_exist_and_nodes_have_main():
    setup = open(os.path.join(PKG, "setup.py")).read()
    for mod in re.findall(r"=\s*langrobot_semantic\.(\w+):main", setup):
        tree = ast.parse(open(os.path.join(PKG, "langrobot_semantic", mod + ".py")).read())
        assert any(isinstance(n, ast.FunctionDef) and n.name == "main" for n in tree.body), mod
    assert len(re.findall(r":main", setup)) == 3


def test_ros_imports_only_inside_functions():
    for fn in ("detector_node", "association_node", "map_recorder_node", "conversions"):
        tree = ast.parse(open(os.path.join(PKG, "langrobot_semantic", fn + ".py")).read())
        for n in tree.body:
            if isinstance(n, (ast.Import, ast.ImportFrom)):
                names = [a.name for a in n.names] + [getattr(n, "module", "") or ""]
                assert not any(x.split(".")[0] in ("rclpy", "sensor_msgs", "tf2_ros", "cv_bridge", "langrobot_semantic_msgs", "std_msgs") for x in names), (fn, names)


def test_pure_python_modules_do_not_import_ros():
    for fn in os.listdir(os.path.join(ROOT, "semantic_pipeline")):
        if fn.endswith(".py"):
            src = open(os.path.join(ROOT, "semantic_pipeline", fn)).read()
            assert not re.search(r"^\s*(import|from)\s+(rclpy|rospy|sensor_msgs|tf2_ros|cv_bridge)", src, re.M), fn


def test_topics_agree_between_config_and_msgs_readme():
    cfg = open(os.path.join(PKG, "config", "semantic.yaml")).read()
    readme = open(os.path.join(ROOT, "ros2", "README.md")).read()
    for t in set(re.findall(r"(/semantic/\w+)", cfg)):
        assert t in readme, t


def test_msg_files_exist_and_listed_in_cmake():
    d = os.path.join(ROOT, "ros2", "langrobot_semantic_msgs")
    cm = open(os.path.join(d, "CMakeLists.txt")).read()
    for f in os.listdir(os.path.join(d, "msg")):
        assert f"msg/{f}" in cm, f


def test_detector_required_params_are_empty_in_config():
    p = _yaml_section(open(os.path.join(PKG, "config", "semantic.yaml")).read(), "detector_node")
    for k in ("robot", "detector_plugin", "depth_plugin", "depth_mode", "camera_optical_frame", "image_topic", "camera_info_topic"):
        assert p[k] in ('""', ""), f"{k} must stay empty until INTERFACE.md supplies it: {p[k]!r}"


def _msg(d):
    v = lambda a: NS(x=a[0], y=a[1], z=a[2])
    return NS(detection_id=d["detection_id"], robot=d["robot"], frame_id=d["frame_id"], t_s=d["t_s"], class_name=d["class"],
              confidence=d["confidence"], position=v(d["position"]), yaw_rad=d["yaw_rad"], dimensions=v(d["dimensions"]),
              camera_position=v(d["camera_position"]), depth_est_m=d.get("depth_est_m", float("nan")), depth_ref_m=d.get("depth_ref_m", float("nan")))


def test_conversion_round_trip_and_nan_means_absent():
    d = {"detection_id": "a", "robot": "r1", "frame_id": 3, "t_s": 1.5, "class": "pallet", "confidence": 0.9, "position": [1, 2, 0.5],
         "yaw_rad": 0.3, "dimensions": [1.2, 0.8, 1.0], "camera_position": [0, 0, 0.1], "depth_est_m": 4.0}
    back = C.detection_to_dict(_msg(d))
    assert back["class"] == "pallet" and back["position"] == [1, 2, 0.5] and back["depth_est_m"] == 4.0
    assert "depth_ref_m" not in back                     # NaN -> absent
    assert "depth_ref_m" not in C.strip_for_association({**back, "depth_ref_m": 3.9})
    associate([C.strip_for_association(back)])           # association accepts the converted record


def test_association_rejects_depth_ref_so_the_node_must_strip_it():
    import pytest
    d = {"detection_id": "a", "robot": "r1", "frame_id": 3, "t_s": 1.5, "class": "pallet", "confidence": 0.9, "position": [1, 2, 0.5],
         "yaw_rad": 0.3, "dimensions": [1.2, 0.8, 1.0], "camera_position": [0, 0, 0.1], "depth_ref_m": 3.0}
    with pytest.raises(ValueError):
        associate([d])
