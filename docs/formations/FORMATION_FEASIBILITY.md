# Formation feasibility

Code: `formation_catalog.py` (geometry), `formation_feasibility.py` (map, planning, footprint verification; 13 unit
tests), planner modules reused unchanged: `assembly_planner.py` (Hybrid A*), `multi_robot_assembly.py` (paths,
space-time reservation, trackers).

## Physical constants (verified in the sources, 2026-12-04)

| Constant | Value | Source |
|---|---|---|
| wheelbase | 0.23529 m | `ackermann_description/urdf/base.xacro`, `ackermann_bringup/config/controllers.yaml` |
| maximum steering | 0.373302 rad (21.4 deg) | `controllers.yaml` ("must match URDF limit") |
| kinematic minimum turning radius | 0.601 m | wheelbase / tan(max steering) |
| planner turning radius | 0.75 m (assembly planner), 0.80 m (Nav2 Smac) | `assembly_planner.PlannerParams.min_radius`, `nav2_*.yaml` |
| chassis | 0.34 x 0.155 m box, centred on `base_footprint` | `base.xacro` (collision box at +0.131 m from `base_link`, `base_link` 0.13 m behind `base_footprint`) |
| footprint used for checks | 0.34 x 0.21 m | chassis length; rear track 0.182 m + wheel width 0.026 m |
| planner footprint | two discs r 0.115 m at +-0.085 m, + 0.15 m margin | `PlannerParams` |
| forward / reverse | both (reverse penalised, cusps paused) | planner; reverse protection by the rear sensors (B-01) |

The planner's discs do not cover the chassis corners by about 2 cm; the planner's margins (0.30 m between robots,
0.15 m to obstacles) absorb this. Because the owner required complete-footprint checking, every plan is additionally
verified with the exact rectangles (below). This is not a defect; it is recorded so that nobody relies on the discs.

## Levels and checks

| Level | Checks | Where |
|---|---|---|
| GEOMETRY_INVALID | unknown type / parameter, out of range, not finite, wrong array sizes; duplicate positions, footprint overlap, footprint gap < 0.20 m, centre distance < `min_clearance`, extent > 12 m | catalogue, request validation |
| GEOMETRY_VALID | geometry fine; at this place: a slot outside the map, on / near an obstacle (planner discs + margin, chassis rectangle >= 0.10 m), approach lane blocked, slot not connected to the leader's free area, or no plan | `slot_problems`, `assess` |
| ASSEMBLABLE | assignment, one Ackermann path per robot, reservation schedule, **and** the complete-footprint verification of the whole schedule (every robot pair >= 0.20 m apart, every chassis >= 0.10 m from obstacles at every 0.2 s sample, waiting / driving / parked) | `assess`, `verify_footprints` |
| DRIVABLE | additionally single lane behind a front-most leader, orientation 0 | catalogue |

Unreachable slots are never forced: a slot that is blocked, outside the map or separated from the leader's area is
reported with its index and reason, and nothing moves. Alternatives (`suggest_alternatives`): rotations, a smaller
scale, then other formation types, narrowest first; their slots are free and connected at the same place, but they
are **not planned** (labelled as such).

## Assignment

Leader (ID 1) -> slot 0 always. Followers: Hungarian method on the **squared** obstacle-aware path length from the
robot to the slot's approach pre-pose (the planner always enters a slot along a 1.0 m straight lane). Squaring is
needed: when all robots move the same way, every assignment has the same total length and the plain sum picks an
arbitrary one - in G-run development it reversed a column (robot 2 -> slot 4, robot 7 -> slot 1), which forces robots
to pass each other in one lane. Ties are broken deterministically (robot ID). Identical inputs -> identical plans
(unit-tested). Path crossings and passing are resolved by the reservation schedule; a robot is never assigned a slot
it cannot reach.

The existing `multi_robot_assembly.assign_slots` (plain sum) is unchanged and still used by the original assembly
from scattered spawns, where exact ties are unlikely. Recorded as a finding, not changed (outside the formation
programme's need; no observed failure there).

## Planning priority and anchor (stationary re-assembly)

* Priority order: slot index, front-first (unpacking a packed formation: the robot in front leaves first), rear-first,
  nearest-first; tried in this order, the first verified plan wins (more orders = more interrupted configurations can
  be re-planned, see G15e).
* Reserved gap between footprint discs for formation plans: **0.35 m** (assembly: 0.30 m). In Gazebo (G15e) tracking
  deviated about 0.10 m from a 0.30 m plan during a dense reshuffle and tripped the unchanged 0.38 m runtime guard;
  0.35 m plans >= 0.58 m disc distance. 0.40 m is impossible: the standard 0.8 m column itself has 0.63 m.
* In place (leader slot at the leader's pose) a packed 0.8 m column can only "transition" to a column: every robot is
  boxed in by its neighbours, which the planner treats as obstacles until they have moved. The anchor is therefore
  searched 0, 1, 2, 3, 4, 6 m ahead of the leader (nearest first, first verified plan wins); the result reports the
  anchor used. `--anchor-ahead` fixes it.
