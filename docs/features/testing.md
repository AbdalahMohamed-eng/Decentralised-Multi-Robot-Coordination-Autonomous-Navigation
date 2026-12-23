# Testing

Three levels. A higher level is needed before something counts as working.

| Level | Command | Time | Proves |
|---|---|---|---|
| 1. unit tests | `./langrobot test` | 6 min | the logic does what it should |
| 2. offline mission | `./langrobot preview`, `direction-test` | `preview` 1 to 5 min, `direction-test` 10 to 60 min | the real nodes work together, on a simple simulator without Gazebo, SLAM and Nav2 |
| 3. Gazebo run | `./langrobot explore --watch` | 15 to 60 min | it works in the simulation |

Results of level 2 are marked **PLANNED**, of level 3 **GAZEBO-EXECUTED**. A run is accepted only after the owner has watched it in RViz. None of the levels
says anything about physical robots.

## The nine checks after a run

`eval/final_map.py` writes them to `part_done.json`:

1. the mission ended by itself
2. every area is done
3. every area is fully scanned (what was given up is listed)
4. at least 98 % of the floor is mapped
5. no collision
6. position transforms never more than 0.5 s late (otherwise the run is invalid: the computer was too slow)
7. the common map and every robot's own map are saved
8. no goal outside the robot's own area
9. no robot sent away from unfinished work

The limits are provisional. They are in `eval/final_map.py`.

`METRICS.md` in `src/langrobot_mapscale` defines coverage, map agreement, overlap and distance.

## What a run records

`manifest.json` (git commit, world checksum, seed, start poses, every setting, versions), `truth.csv` (true positions), `maps.npz`, `allocation.jsonl` (every goal),
`safety_events.jsonl`, `launch.log`. The run refuses to start if the installed build differs from the source, if another simulation is running or if the
computer is busy. Runs are never overwritten.

A video of any run, drawn from this data afterwards:

```bash
python3 src/langrobot_mapscale/eval/replay_video.py runs/<date>/sector_division/<name> replay.mp4
```

## Trying a failure

```bash
FAIL="robot4 60" bash src/langrobot_mapscale/eval/division_go.sh my_failure_run
```

switches robot 4 off 60 s after the start.

## Rules for changes

- a bug fix comes with a test that fails without the fix
- no safety limit is changed to make a test pass
- `ruff check .` is clean
- after changing topics or parameters: `python3 tools/make_reference.py` (a test checks it)
