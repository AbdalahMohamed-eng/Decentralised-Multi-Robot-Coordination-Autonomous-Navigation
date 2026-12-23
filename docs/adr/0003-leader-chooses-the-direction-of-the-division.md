# ADR 0003: the leader chooses whether the hall is cut across or along its way

Date: 2026-12-23. Status: proposed (owner's request of 2026-12-23; the numbers below are offline). Supplements the sector division of 2026-12-20.

## Context

Until now the leader always cut the hall into bands across its way ("vertical"). In a long hall that gives every robot a block that
needs several passes. The owner asked for a leader that chooses between a vertical and a horizontal division, and for a test of that
choice against the best one.

## Options

1. Always vertical (as before), or always horizontal.
2. The leader plays both divisions through on its map so far (nearest unknown spot, lines of sight). Built and tried on 21 halls: 12 right;
   its result depended on single frontiers and did not follow the measured times (correlation -0.14).
3. A simple estimate from what the leader has measured: the way to the region plus the passes a robot needs along its longer side.

## Decision

Option 3 (`langrobot_mapscale/direction.py`). Per region: (way + passes x longer side) / 0.4 m/s + 10 s per turn, passes = shorter side / 4.5 m,
rounded up. The direction whose slowest robot is faster wins; a tie goes to the lanes along the way. Three rules come first:
no lanes without a measured rear end and side reports; no strips narrower than 2.5 m; a corrected front wall moves the lines but does not turn them.
The two numbers 4.5 m and 10 s were chosen on 23 offline halls; the check uses other halls and the three worlds.

## Result of the check (offline, 2026-12-23, docs/TEST_RESULTS.md 5bc)

15 halls (three worlds, two team sizes, two start formations, nine generated halls that were not used for tuning), 4 missions per direction, 120
missions. The leader chose the better direction in 10 of 15 halls. Only in 6 halls is the difference larger than chance; there it was right in 3. Time lost
against the better direction: leader 11 %, always vertical 10 %, always horizontal 10 %. **So the choice gives no advantage over a fixed
direction.** An always right choice would save about 10 %.

A horizontal division is a vertical one in a frame turned by 90 degrees, so regions, goals, helping and the closing rule are shared code.

## Consequences

- `/team/division` carries `direction` and two frames (`frame`, `start_frame`).
- With lanes, robots are assigned by the shortest ways and not by their place in the column, so ways can cross right after the division; the
  separation guard and the route reservation handle it as before.
- The default in the launch file stays `vertical`. `auto` can become the default only when it beats both fixed directions in `eval/direction_check.py
  --suite --repeats 4` on halls it was not tuned on, and has passed in Gazebo.
- One mission per direction proves nothing: the same mission varies by 9 to 80 s (standard deviation) when the maps are shifted by 3 cm.
