# semantic_factory — harness for the semantic mapping study (no results yet)

Branch `feat/semantic-factory`. **Nothing here has been run on ROS 2 / Gazebo / a GPU; none exists in the authoring container. There are no results.**
Start with `REPORT.md` (skeleton), then `INTERFACE.md` (what the LiDAR study must supply).

| Path | What |
|---|---|
| `worlds/factory.sdf` | realistic factory hall, 48 × 30 m, 127 objects (Gazebo Harmonic SDF 1.9; not loaded in Gazebo) |
| `worlds/factory_inventory.json` | ground-truth object list derived from the SDF: class, pose, dimensions, zone |
| `WORLD.md` | dimensions, zone layout, aisle check, deviations |
| `METRICS.md` | metric specification with formulas, **frozen 2026-12-18** (`metrics-spec/1.0`); `FROZEN.json` holds its hashes, `tests/test_frozen.py` guards them |
| `semantic_eval/` | the evaluator (reads the inventory; the only code allowed to) |
| `tests/` | offline tests on synthetic maps and on the world → inventory chain |
| `tools/` | `gen_factory_world.py` (seeded), `derive_inventory.py` |
| `INTERFACE.md` | five items required from the LiDAR divided-exploration study, each marked required / unknown |
| `REPORT.md` | skeleton, every section empty |
| `MANIFEST.json` | file hashes, spec version, checks executed, retry log |

```bash
# from this directory, Python 3 + numpy (+ pytest)
python3 tools/gen_factory_world.py            # rewrites worlds/factory.sdf (deterministic)
python3 tools/derive_inventory.py             # rewrites worlds/factory_inventory.json from the SDF
python3 -m pytest -q tests                    # offline checks, synthetic input only
python3 -m semantic_eval.evaluate --inventory worlds/factory_inventory.json --map <semantic_map.json> --out <result.json>
# on the study machine, first:  gz sdf -k worlds/factory.sdf     (never run by the author)
```

Hard rule: no detection or association code may import `semantic_eval` or read the inventory / the SDF's object names.
