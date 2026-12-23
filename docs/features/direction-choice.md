# Vertical or horizontal: the direction of the division

The leader can cut the hall in two ways, and it can choose one itself.

![Areas in the warehouse with both directions](../images/directions_warehouse.png)

| | Vertical (default) | Horizontal |
|---|---|---|
| the lines run | across the leader's way | along the leader's way |
| areas | bands one behind the other, each with a left and a right half | lanes side by side, each with a rear and a front half |
| who gets what | by the place in the formation: front robots front bands | shortest ways, calculated for all robots together |

> **State:** tested offline. One Gazebo run (`n7_clean_auto1`): the leader chose horizontal and the lanes worked, but the run hit its 300 s limit at
> 99.8 % because two boxed-in robots were parked for two minutes. That fault is corrected, the correction has not run in Gazebo. `vertical` has many runs.

## How the leader decides (`auto`)

1. Every robot reports how far it sees ahead, behind and to the sides. From that the leader knows the hall's length and width.
2. It draws both divisions and assigns the robots.
3. For every robot it estimates: way to the area, plus one drive per 4.5 m of width along the longer side at 0.4 m/s, plus 10 s per turn.
4. The mission takes as long as its slowest robot. The direction whose slowest robot is faster wins.

Three rules come first: no horizontal cut without a measured rear wall and side walls, no strips narrower than 2.5 m, and a corrected front wall moves the
lines but does not turn them. The decision and its reason are in `/team/division` (field `direction`) and in the run's `division.json`.

## Is its choice the best one?

**Not often enough.** 15 halls, each played four times vertically and four times horizontally (120 offline missions, no contact, all finished):

| Hall | Vertical, s | Horizontal, s | Better | Leader chose |
|---|---|---|---|---|
| warehouse, 7 robots | 219 ± 52 | 185 ± 23 | not clear | horizontal |
| warehouse, wedge start | 228 ± 62 | 202 ± 18 | not clear | horizontal |
| warehouse, 4 robots | 289 ± 48 | 195 ± 9 | **horizontal** | vertical, wrong |
| factory, 7 robots | 354 ± 32 | 466 ± 45 | **vertical** | horizontal, wrong |
| factory, 4 robots | 310 ± 41 | 415 ± 27 | **vertical** | vertical, right |
| plant, 7 robots | 743 ± 80 | 688 ± 55 | not clear | horizontal |
| nine generated halls | | | **clear in 3** | right in 2 of the 3 |

- In 9 of 15 halls both directions are equally good within chance.
- In the 6 halls with a clear difference the leader was right in 3.
- Time lost against the better direction: leader 11 %, always vertical 10 %, always horizontal 10 %. A perfect choice would save about 10 %.

So the feature works, but the choice brings nothing yet, and the default stays `vertical`. The estimate knows the hall's size, not what stands in it: in the
factory it did not see that the lanes run into the racks. The full table is in [TEST_RESULTS.md](../TEST_RESULTS.md), section 5bc, the reasons for this rule in
[ADR 0003](../adr/0003-leader-chooses-the-direction-of-the-division.md).

## Test it yourself

The leader decides, no Gazebo, 1 to 5 minutes:

```bash
./langrobot preview --direction auto --world warehouse
```

Is its choice the best one here? Three missions per direction and one with the leader, 10 to 60 minutes:

```bash
./langrobot direction-test --world warehouse --robots 4 --distance 1.0
```

The answer looks like this: `vertical 289 ± 48 s, horizontal 195 ± 9 s; the leader chose vertical: 48 % slower`. "Within chance" means that the difference is
smaller than what repeating the same mission gives.

In Gazebo:

```bash
./langrobot explore --direction auto --watch
```

## In the code

| File | Task |
|---|---|
| `langrobot_mapscale/direction.py` | turned frame, assignment, estimate, choice (pure functions) |
| `langrobot_mapscale/sector_division.py` | cuts the hall, keeps the decision |
| `eval/direction_check.py` | the comparison |
| `test/test_direction.py` | 31 unit tests |

A horizontal division is a vertical one in a frame turned by 90 degrees, so goals, helping and "area done" use the same code.
