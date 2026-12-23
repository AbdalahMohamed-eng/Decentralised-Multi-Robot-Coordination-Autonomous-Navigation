# Branch `feat/semantic-offline`

A separate study that is not in `main`: from single detections ("a pallet, 4 m ahead") to a map that names its objects. **Only the calculation part exists. All its
numbers come from made-up detections; nothing has run in ROS or Gazebo.** It is proposed for `main` in pull request 1.

## What is in it

Everything is in the folder `semantic_factory`:

| Part | Content |
|---|---|
| `worlds/` | a factory hall of 48 x 30 m with 127 objects, and the list of the true objects |
| `synthgen/` | makes artificial detections with adjustable errors |
| `semantic_pipeline/` | puts detections on the map and joins those of the same object |
| `semantic_eval/` | compares the result with the true list |
| `offline/` | the experiments, their results and the report |
| `ros2/` | ROS nodes, written but never built |

```mermaid
flowchart LR
  A[artificial detections] --> B[association:<br/>which ones are the same object?] --> C[map with named objects] --> D[evaluator]
  E[true object list] --> A
  E --> D
```

The association never sees the true list; a test guards this.

## Run

Needs only Python 3 with numpy and pytest. Run inside the folder:

```bash
cd semantic_factory && python3 -m pytest -q tests
```

91 tests, about half a minute (all passed on 2026-12-23). An experiment:

```bash
cd semantic_factory && python3 -m offline.sweep sensitivity
```

## Results (artificial detections, seven robots)

How exact must a detection be, so that the map stays right?

| Error of a detection | One object becomes two from | Two objects become one from |
|---|---|---|
| position | 0.12 m | 0.22 m |
| direction | 1.6 degrees | 2.6 degrees |

These are requirements for a real detector, not measurements of one.

## Limits

- No real detector has been connected, and the hall has never been loaded in Gazebo.
- Five things are still open before a real test, for example start places and stop condition; see `semantic_factory/INTERFACE.md`.
- The branch began on an older state of the project, so it still has the old folder structure.

More, on the branch itself: `semantic_factory/README.md` and `semantic_factory/offline/REPORT.md`.
