# Branch `feature/leader-direction`

The leader can cut the hall across its way (vertical) or along it (horizontal), and it can choose by itself (auto). A test compares its choice with the better of the
two. Builds on `feature/sector-division`.

## What is new

| File in `src/langrobot_mapscale` | Task |
|---|---|
| `langrobot_mapscale/direction.py` | time estimate and choice, plain Python |
| `langrobot_mapscale/sector_division.py` | cuts the hall in both directions |
| `eval/direction_check.py` | plays both directions several times and judges the leader |
| `test/test_direction.py` | unit tests |

There is no new node and no new topic. The setting is `div_direction` with `vertical` (default), `horizontal` or `auto`. The decision and its reason are in
`/team/division`, field `direction`.

## How the leader decides

1. Every robot reports how far the floor is free, so the leader knows the length and width of the hall.
2. For both cuts it estimates every robot's time: the way to its area, one drive per 4.5 m of width at 0.4 m/s, 10 s per turn.
3. A mission takes as long as its slowest robot. The cut whose slowest robot is faster wins.

## Build and run

```bash
colcon build --base-paths src
```

One mission in Gazebo, the leader decides:

```bash
ARGS='div_direction:=auto' TESTS=0 bash src/langrobot_mapscale/eval/division_go.sh my_auto_run 300
```

Is its choice the best one? Without Gazebo, 10 to 60 minutes:

```bash
python3 src/langrobot_mapscale/eval/direction_check.py --world depot -n 7 --repeats 3 --out direction_result
```

## Results

**The feature works, but the choice brings no advantage. So `vertical` stays the default.**

PLANNED, 15 halls, four missions per direction in each, 120 missions:

| | |
|---|---|
| halls where both cuts are equally good within chance | 9 of 15 |
| halls with a clear difference, leader right | 3 of 6 |
| time lost, leader decides | 11 % |
| time lost, always the same cut | 10 % |

GAZEBO-EXECUTED on 2026-12-23, one run (`n7_clean_auto1`): the leader chose horizontal and 99.76 % were mapped, but one of eight areas was not finished in
the 300 s, and one crate was passed with less than 10 cm. 7 of 9 checks passed. Not checked in RViz by the owner.

## Limits

The leader knows how large the hall is, not what stands in it. In the factory it chose lanes that ran straight into the racks. A better choice needs a first look
at the inside of the hall.

More: [direction choice](../features/direction-choice.md), [decision record](../adr/0003-leader-chooses-the-direction-of-the-division.md).
