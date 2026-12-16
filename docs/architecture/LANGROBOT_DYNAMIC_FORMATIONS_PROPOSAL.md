# Dynamic multi-formation system — design proposal (awaiting approval)

2026-12-03. **Nothing in this document is implemented.** Offline checks were run in an isolated copy
(`scratchpad/formations/`) with ideal kinematics; they are not Gazebo or hardware evidence. The running
regression uses the live tree through the symlink install, so no code there will change while it runs.

## 1. Findings that shape the design

| Finding | Evidence |
|---|---|
| A stationary column (0.8 m) **cannot be re-arranged directly** into a wide formation: the existing Hybrid A* planner finds no path (3-3-1, grid, circle, teams) because neighbours box each robot in | offline `plan_assembly`, lateral spacing 0.6, 0.75, 0.9 m |
| After the column is first opened to 1.4 m spacing, the same planner plans column → 3-3-1 (0.75 m lanes): 31 s planned, up to 5 robots moving, 1 reversing | offline |
| Wide → column plans directly: about 60 s, 3 robots reversing (3-3-1) | offline |
| Changing slots **while driving straight**, with the existing follower law and gradually changed offsets, works without reversing: 65–78 s, 13–16 m of leader travel, minimum footprint-disc distance 0.62 m, final error 0.10 m | offline, 3-3-1 and 2×4 grid |
| Robot minimum turning radius is 0.60 m. A lane `d` metres inside a turn needs leader radius ≥ 0.60 + d; today Nav2 plans turns of 0.65–0.8 m | geometry |
| The leader's LiDAR/Nav2 verify only a narrow corridor (`robot_radius` 0.2 m). Side lanes are **not** verified, and ultrasonics do not look sideways | code |

## 2. Representation

A formation is a list of seven slots in the **leader's path coordinates**: `s` metres of arc length behind
the leader and `d` metres left of the path. The leader (ID 1) is always at (0, 0) and keeps its meaning:
the only navigator. `follower_controller` already tracks (`path_offset`, `lateral_offset`). All headings
follow the direction of travel. A new formation is one geometry function plus a number in a registry
(pure module `formation_geometry.py`).

| # | Formation | Slots (defaults) | Limits (validated, otherwise rejected) | Width / min leader radius |
|---|---|---|---|---|
| 0 | Single column | s = 0.8k | spacing ≥ 0.7 | 0 / as today |
| 1 | Grid `rows×cols` (default 4 rows × 2 cols) | row-major, front to back; leader in the front row, centre-most column | rows·cols ≥ 7; lateral ≥ 0.75; longitudinal ≥ 0.75; width ≤ 1.6 | 0.75 (2 cols) / 1.5 m; 3 cols 1.5 / 1.5 m. **4 columns (2.25 m) rejected in v1** |
| 2 | Circle | θk = 2πk/7: s = r(1−cos θ), d = r sin θ; leader at the front point; r = 0.9 | r 0.81–0.9; optional follower at the centre (6 on the ring, r ≥ 0.75) | 1.75 / 1.6 m |
| 3 | Two teams | A = IDs 1,2,3; B = IDs 4–7; internal columns. Team reference: ID 1 and ID 4 (**ID 4 is only a geometry reference, not a navigator**) | axis `longitudinal` (default, gap 1.6) or `lateral` (distance 0.75–1.0) | longitudinal 0 / as today |
| 4 | Three-abreast 3-3-1 | rows s = 0, L, 2L; lanes d = +W, 0, −W; last row centre; W = 0.75, L = 0.8 | W 0.75–0.8; L ≥ 0.75 | 1.5 / 1.5 m |

*Centre and orientation:* both follow from the leader's pose. A circle with an arbitrary fixed centre, or
rotated so that followers sit ahead of the leader, is **not supported**: nothing verifies that space.

## 3. Slot assignment (deterministic)

Leader → slot 0. Team membership is fixed by ID. Followers are ordered by current distance along the path
(ties: lower ID) and fill target slots ordered by (`s`, then left before right), so longitudinal order is
never exchanged. Same positions in, same assignment out. The stationary planner path uses the existing
Hungarian assignment with ID tie-breaks.

## 4. Transitions

**Primary: moving transition** (forward only): (1) open longitudinal spacing to 1.2 m, (2) move into
lanes, (3) close up to the target. Each stage must be verified on every robot before the next starts.
It needs a straight, mapped-free corridor of formation width, about 16 m.

**Fallback (later increment): stationary transition** with the existing planner, schedule and runtime
separation monitor, preceded by the opening stage. Used to return to column where there is no corridor.

```
FORMATION_ACTIVE(current) ─command─► COMMAND_RECEIVED ─► VALIDATING ─► PLANNING ─► TRANSITIONING (open ► lanes)
      ▲                                    │ reject (reason)  │                       │
      └──── FORMATION_VERIFICATION ◄── ALIGNING (close up) ◄──────────────────────────┘
 any moving state ─ robot cannot reach its stage target in time ─► TRANSITION_FAILED (swarm held; operator
                    chooses: retry, or return to column)
 any state ─ E-stop / fleet fault (communication, localisation, sensor, motor) ─► SAFE_STOP ─ operator
             reset/resume ─► VALIDATING again (never blind continuation)
```
VALIDATING requires: swarm RUN, formation intact, all seven healthy, no active navigation goal, parameters
within limits, and every lane clear in the SLAM map (unknown counts as not clear). A new formation is
reported active only after all seven are in position (≤ 0.15 m, ≤ 0.25 rad) and stationary for 2 s.
One blocked robot: existing formation-integrity policy (wait, then hold). No automatic deforming in v1;
the manager reports "corridor too narrow: select column".

## 5. Interfaces and required changes

* `langrobot_msgs/srv/SetFormation`: `uint8 formation_id`, optional numbers (0 = default): `spacing`,
  `lateral_spacing`, `longitudinal_spacing`, `rows`, `cols`, `radius`, `team_distance`, `team_axis`,
  `center_robot`; response `accepted`, `reason`, `request_id`.
* `langrobot_msgs/msg/FormationStatus` (latched): requested, current, state, per-robot ID/slot/s/d/error, reason.
* `langrobot_msgs/msg/FormationAssignment` (latched): per-robot targets, with epoch.
* One new node, `formation_manager`; CLI `ros2 run langrobot_formation formation_cli <0-4> [--radius …]`.

| Existing part | Change |
|---|---|
| follower_controller | accept assignments; ramp offsets; handle a slot level with the leader on curves; lane-aware gap check |
| leader Nav2 | per formation: minimum turning radius, costmap radius (half width + 0.2), speed cap v ≤ 0.45·R/(R+d) (≈ 0.28–0.33 m/s). Runtime reconfiguration under Humble **must be verified first**; otherwise formation-specific parameters need a Nav2 restart |
| fleet_monitor / integrity | expected positions per formation instead of "slot − 1 ahead"; degraded tail by rearmost `s` |
| formation_visualizer, metrics_logger | draw and measure against assigned slots |
| ultrasonic supervisor, E-stop, leadership | unchanged: still the only path to the motors |

## 6. Safety position

Wide formations are **less protected than the column**: followers leave the leader's driven track, side
lanes are checked only against the SLAM map, and there is no side sensing. Moving obstacles beside a
follower are not detected until they enter its front or rear cones. This depends on accurate follower
positioning, which today is simulated. Wide formations are therefore for open, mapped space; narrow
passages need the column. Per-robot LiDAR is the real remedy.

## 7. Increments (each: unit tests, then Gazebo, then regression)

| Step | Content |
|---|---|
| 1 | Geometry, validation, assignment, service, status, CLI — accepts/rejects, **no motion** |
| 2 | Moving transitions without lateral offsets: column spacing, two teams longitudinal |
| 3 | 3-3-1 and 2-column grid on straight corridors; Nav2 limits; lane check |
| 4 | Curves and turns in wide formations |
| 5 | 3×3 grid, circle, two teams lateral |
| 6 | Stationary fallback; obstacle and failure matrix; performance comparison against the column |

## 8. Not supported in the first implementation

Follower leader takeover; independent navigation by team B or any follower; 4-column grid; fixed-centre or
rotated circle; reversing in formation; formation change during assembly, exploration or column backup;
automatic deforming; any claim that all formations work in all environments.

## 9. Order relative to the validation campaign

The safety regression is unfinished. Implementation starts in the isolated copy and is merged only after
that regression has passed (or its failures are fixed), so both results stay attributable.
