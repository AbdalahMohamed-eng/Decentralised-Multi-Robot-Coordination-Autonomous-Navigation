# Rack factory: main world for the collaborative-mapping study (task 2.1)

Status: **PROPOSAL, needs approval.** No world file has been built. Sizes are design choices; run times are estimates.

## Size

**40 x 28 m** (1 120 m2), down from the 60 x 40 m first suggested, to keep run times affordable at the measured
real-time factor. The compute pilot (P1) checks this size before it is frozen.

*Correction (2026-12-16, after approval):* this section first said the swarm speed limit is 0.18 m/s. That is only the
column-backup speed. The leader's Nav2 limit, which governs exploration, is **0.35 m/s**, so runs are about half as
long as first estimated. The layout is unchanged.

## Layout

| Element | Size | Purpose |
|---|---|---|
| Outer walls | 0.2 m thick, 2.5 m high | closed hall |
| Depot (south-west) | 10 x 6 m, open | start positions for 1, 2, 4 and 7 robots |
| Main aisles | 4.0 m; one east-west, one north-south | teams pass each other |
| Rack rows | 1.0 m deep, 2.5 m high, 8-14 m long | block the LiDAR's view |
| Working aisles | 2.4 m | room to turn: the 0.8 m turning radius needs about 2 m for a U-turn |
| Dead-end bays | 3 bays, 2.4 m wide, closed at one end | exploration cost of a detour |
| Narrow aisle | 1 aisle, 1.2 m, open at both ends | no turning inside; tests H4 |
| Pillars | radius 0.25 m, 4 to 6 | landmarks that reduce aisle symmetry |

Long identical aisles make SLAM loop closure ambiguous, so rack lengths differ and pillars are placed asymmetrically.

## Known simplification

Racks are solid boxes down to the floor. A real rack shows a 2-D LiDAR at 0.21 m mostly its legs and stored pallets.
This must be stated in the thesis.

## Layout variants (task 2.3)

One tuning layout (same elements, different arrangement; used only to tune exploration) and two evaluation variants with
the rack rows rotated or re-spaced.

## Speed

Keep Nav2's existing 0.35 m/s in mapping mode (mapping-mode proposal, decision D8). No speed change is needed.
