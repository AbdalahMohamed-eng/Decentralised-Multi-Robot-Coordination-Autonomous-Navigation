# ROS 2 drop-in package (files only)

**Never built, never launched, never imported under ROS.** This container has no ROS 2, Gazebo or GPU. Nothing in this directory is a
result about the real system. The only things checked are static: `tests/test_ros_package.py` (parameter file equals the Python
defaults, entry points exist, topics agree, conversions round-trip on duck-typed objects, the pure-Python modules do not import ROS).

| Package | Content |
|---|---|
| `langrobot_semantic_msgs` | `Detection`, `DetectionArray`, `SemanticRecord`, `SemanticRecordArray`, `FrameLog` |
| `langrobot_semantic` | `detector_node`, `association_node`, `map_recorder_node`, `launch/semantic.launch.py`, `config/semantic.yaml` |

Run (once built, on the study machine): `ros2 launch langrobot_semantic semantic.launch.py semantic_factory_dir:=/abs/path/semantic_factory robots:=r1,r2`.
The launch puts `semantic_factory/` on `PYTHONPATH`; the nodes import `semantic_pipeline` from there. Every unknown is an empty
required parameter and the node exits on an empty one.

## Topics

| Topic | Type | Publisher → subscriber |
|---|---|---|
| `/semantic/detections` | `DetectionArray` | each `detector_node` → `association_node`, `map_recorder_node` |
| `/semantic/records` | `SemanticRecordArray` | `association_node` → `map_recorder_node` |
| `/semantic/frame_log` | `FrameLog` | each `detector_node` → `map_recorder_node` |
| `/semantic/stop` | `std_msgs/Empty` | study harness → `map_recorder_node` (writes `semantic_map/1` JSON) |

## Node → pure-Python module → what is still missing

INTERFACE.md items: **1** start poses / robot ids, **2** stop condition, **3** exploration configuration, **4** robot footprint,
**5** camera intrinsics and mounting (plus the simulated depth sensor).

| Node | Wraps | Still needs |
|---|---|---|
| `association_node` | `semantic_pipeline.association.associate`, `AssocParams` | Nothing from INTERFACE.md. Now incremental (`IncrementalAssociator`), identical to the batch result when fed in time order; holds detections `reorder_window_s` (uncalibrated) to restore order across robots and drops stragglers with a warning. |
| `map_recorder_node` | `semantic_pipeline.semantic_map.build_map` | **2** (stop condition: who publishes `/semantic/stop` and when); **1** (robot ids → `run`). It writes `simulation_only: true`; the single R4 hardware run must override it. |
| `detector_node` | `semantic_pipeline.backproject` (`backproject`, `oriented_box_from_points`) | **5** (intrinsics via `CameraInfo`, mounting via TF, frame-id mismatch `camera_link_optical` vs `camera_optical_frame` fixed, simulated depth sensor and its range convention); **3** (rate, compute budget; drops need a multithreaded executor, see the module docstring); **1** (robot ids); a detector plugin and a depth plugin — **no model is chosen here**. |

Not wrapped (offline only): `synthgen/` (the generator), `semantic_eval/` (the evaluator). Neither runs in ROS; the evaluator reads the
inventory and the dumped `semantic_map/1` file after the run.

## What must be true of the real detector

- `depth_est_m` / `depth_ref_m` are **ranges along the viewing ray**, not z-depths (METRICS.md 1.1). Back-projection converts range to z-depth before use.
- No ground truth reaches this package: detections carry only what the camera and depth plugin produced.
