# Worlds

Three worlds are in use. Each is a file in `src/langrobot_mapscale/worlds/`; the settings that belong to it (size of the scored area, camera)
are in `src/langrobot_mapscale/config/worlds.yaml`.

| Command name | File | Size | What is inside | Use |
|---|---|---|---|---|
| `warehouse` | `depot.sdf` | 30 x 15 m | crates, pillars, stairs, a parked vehicle, a roof | the usual test, quickest |
| `factory` | `factory_real.sdf` | 30 x 20 m | racks, machines, a welding cell, a conveyor, long aisles, floor markings | the usual second test |
| `plant` | `factory_plant.sdf` | 60 x 40 m | two 32 m production lines, machine halls, a press shop, storage | only for finished features |

`depot.sdf` is a copy of the upstream robot project's warehouse. `factory_real.sdf` and `factory_plant.sdf` are written by
`make_factory_real.py` and `make_factory_plant.py`. What a robot can hit in `factory_real` has the outline of the simpler `factory.sdf`, so results
in both can be compared.

Kept only so that earlier runs can be repeated: `warehouse.sdf` (40 x 30 m, **not** the "warehouse" above), `factory.sdf`, `factory_large.sdf`. The
leader-follower simulation has its own environments: `rooms`, `warehouse`, `factory`, `factory_dense`.

## What has been run in Gazebo

| World | Exploration runs that finished |
|---|---|
| warehouse (`depot`) | many, 7 robots; the last one 194 s, 99.4 % |
| factory (`factory_real`) | one, 7 robots, 660 s, 99.99 %, before the last two code changes |
| `factory.sdf` | three, 7 robots, 425 to 671 s |
| `warehouse.sdf` | one, 4 robots, 797 s |
| plant | **none**; offline only |

## What each world is hard for

- **warehouse**: seven robots start in a narrow column, so getting apart is the problem; the stairs are lower than the LiDAR sees.
- **factory**: in a long aisle between two parallel walls a LiDAR cannot tell how far along it is; a robot's map jumped by 0.8 m there until the
  limit for accepting a loop closure was tightened.
- **plant**: walls are farther away than the LiDAR's 12 m, so the leader measures only a lower bound of the hall.

## Adding a world

1. Put `<name>.sdf` in `src/langrobot_mapscale/worlds/`.
2. Add `<name>` to `config/worlds.yaml`: `score_box` (inside of the hall), `canvas` (must contain it), `overhead_camera`.
3. Check it: `python3 src/langrobot_mapscale/eval/check_worlds.py`.
4. For the `./langrobot` command, add it to `WORLDS` in `src/langrobot_cli/langrobot_cli/config.py`.

The robots never read the world file. It is used by the simulator and, after a run, by the scoring.
