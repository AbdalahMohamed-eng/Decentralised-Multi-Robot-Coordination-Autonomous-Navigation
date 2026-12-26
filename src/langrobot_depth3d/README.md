# langrobot_depth3d

The colour pictures of a run become a 3D model of the hall. Guide: [docs/features/2d-to-3d.md](../../docs/features/2d-to-3d.md), decision:
[ADR 0008](../../docs/adr/0008-depth-from-single-pictures-then-joining.md).

**Offline.** No ROS nodes, no topics. Nothing here steers a robot.

| File | Task | Needs PyTorch |
|---|---|---|
| `convert.py` | the program behind `./langrobot to-3d` | only with `--source model` |
| `recording.py` | reads the pictures and positions of a run | no |
| `choose.py` | the smallest set of photos that still shows everything, when the robots kept every one (`--photos`) | no |
| `network.py` | one picture in, distances out | yes |
| `cloud.py` | joins the pictures: corrects them against each other, fills the floor between two pixel rows (`fill_m`), drops points that others contradict; one that a single picture sees is kept when no other looks through it (`lone`, only with few pictures) | no |
| `places.py` | corrects the robots' positions: what several robots saw is laid on top of each other | no |
| `draw.py` | a picture of the 3D hall from above | no |
| `dataset.py` | pictures with a known depth, for training and judging | no |
| `train.py` | trains the network further | yes |
| `evaluate.py` | judges the network on the test pictures | yes |

For measurements `convert` also takes `--list test` (only pictures from places the network has never seen), `--camera-errors` (the depth of the simulation with the errors of a
real camera) and `--places` (where the cameras stood). `report.json` keeps all of it with the commit.

Settings with their reasons: `config/depth3d.yaml`.

Test: `python3 -m pytest src/langrobot_depth3d/test` (no PyTorch, no network needed). The training loop itself has no automatic test.
