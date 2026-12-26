# The `./langrobot` command

Type `./langrobot` and answer. Enter takes the value in brackets; a wrong answer is asked again.

| Question | Allowed |
|---|---|
| number of robots | 2 to 7 |
| distance between neighbouring robots | 0.7 to 3.0 m (a comma works as well: `0,8`) |
| formation | column, row, two_teams, double_column, v, wedge, circle, diamond, cross; only those this number of robots can build |
| world | warehouse, factory, plant |
| direction of the division | vertical, horizontal, auto |
| watch in Gazebo and RViz | y or n |

## Commands

| Command | What happens | Gazebo |
|---|---|---|
| `explore` | the team starts in the formation, divides the hall and maps it | yes |
| `preview` | the same mission with the real nodes on a simple simulator, 1 to 5 minutes | no |
| `direction-test` | plays the mission three times vertically, three times horizontally and once with the leader deciding, and compares the averages | no |
| `replay RUN` | plays a finished run in RViz: map, robots, goals, ways, photo places; `--speed 4` is four times as fast as the mission. Runs since 2026-12-26 | no |
| `to-3d RUN` | the pictures of a run (`explore --sensor rgbd --pictures`) become a [3D model of the hall](2d-to-3d.md) | no |
| `assemble` | scattered robots drive into the formation | yes (`--plan-only`: no) |
| `follow` | leader with LiDAR and six followers without; click goals in RViz | yes |
| `formation wedge` | sends a new formation to the running `follow` simulation | needs `follow` |
| `list` | formations, worlds and directions | no |
| `build`, `test`, `doctor` | build, run every offline test, check the installation | no |

Options: `--robots --distance --formation --world --direction --sensor --pictures --camera-errors --time --watch --video --with-tests --name`; `--help` after a command
lists the ones it knows. `--dry-run` shows what would be started and starts nothing.

## Examples

```bash
./langrobot explore --robots 4 --distance 1.0 --formation row --world factory
```

```bash
./langrobot preview --robots 5 --formation v --distance 1.2
```

```bash
./langrobot assemble --formation diamond --distance 1.0 --watch
```

## How it works

1. `config.py` checks every value. The limits come from the formation package, so there is one place for them.
2. `placement.py` looks for a start place in the chosen world where the whole formation has room. If there is none, it says so.
3. `commands.py` turns the values into one command, which is printed, so a run can be repeated by hand.
4. `main.py` starts it.

Exit codes: 0 done, 1 failed, 2 wrong input (nothing was started).

## Where the result is

`runs/<date>/sector_division/<name>/`: `map.png` (the map), `division.png` (who had which area), `manifest.json` (every setting, versions),
`run.json` and `score.json` (time, coverage, contacts). A run is never overwritten.

## Tested

The command has unit tests (wrong values, every formation in every world, the exact command line). `preview` was run (5 robots, v, 1.2 m: 99.8 % mapped,
0 contacts, offline). **`explore`, `assemble` and
`follow` have not yet been started through this command in Gazebo**; the scripts behind `explore` are the ones of the recorded runs, moved to this folder.
