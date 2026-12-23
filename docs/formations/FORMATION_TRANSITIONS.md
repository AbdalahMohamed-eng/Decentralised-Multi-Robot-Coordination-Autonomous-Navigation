# Formation transitions

Approved design (2026-12-04, FORMATION_DESIGN_PROPOSAL.md §5): **stationary re-assembly** through the existing mission
node and assembly planner. On-path transitions while driving (SetFormation) are unchanged and remain blocked in
practice by B-29 (deferred by the owner).

## Responsibilities

| Component | Role |
|---|---|
| `formation_cli` | validates every argument locally, sends `ConfigureFormation`, follows `FormationPlan` |
| `formation_manager` | `/langrobot/configure_formation`: geometry validation (nothing moves), refuses EXECUTE during an on-path transition, forwards to the mission; refuses `SetFormation` while the mission holds a static formation or runs a transition |
| `swarm_mission` | `/langrobot/mission/configure_formation`: checks preconditions, plans in a background thread (the node keeps spinning: heartbeat, safety), executes with the existing reservation trackers, verifies, holds |
| safety supervisors, fleet monitor | unchanged; final authority over every command |

The mission never publishes anything but nominal commands into each robot's supervisor (as for the assembly).

## Preconditions (EXECUTE), all checked before anything moves and again after planning

mission phase READY / ARRIVED / STATIC_HOLD / TRANSITION_FROZEN (or AWAITING_FORMATION for the first assembly at the
rendezvous); swarm RUN; no active navigation goal; every robot HEALTHY (fleet monitor, <= 2 s old); every robot
standing still (its supervisor's final command zero for >= 1 s, leader odometry < 0.02 m/s, estimated position changed < 0.10 m in 2 s: the simulated positioning has 2 cm noise, so short-window speed estimates are not used); no safety stop; fresh poses. A refused request says which condition failed.

## State machine (mission phases)

```
READY/ARRIVED/STATIC_HOLD/TRANSITION_FROZEN --EXECUTE--> FORMATION_PLANNING --plan ok--> TRANSITION_EXECUTION
FORMATION_PLANNING --no plan--> previous phase (REJECTED, problems + alternatives)
TRANSITION_EXECUTION --all done--> TRANSITION_VERIFICATION --static--> STATIC_HOLD
                                                        --drivable--> existing column verification -> READY
any transition phase --fault / separation / stall / swarm stop--> TRANSITION_FROZEN
```

`FormationPlan.state`: PLANNING, PREVIEW_READY, REJECTED, EXECUTING (progress 0..1), VERIFYING, STATIC_HOLD, FROZEN.

## Faults: freeze, explicit recovery

* swarm stop (E-stop, fleet hold): commands zero, nothing ticks; after reset + resume the transition is **FROZEN**,
  it never continues by itself (same policy as B-23 for navigation goals);
* sensor failure / remote stop of a robot, or no safety status: FROZEN immediately;
* measured footprint-disc distance < 0.38 m (`runtime_min_disc_distance`): FROZEN immediately;
* stale poses > 2 s, no progress for `stall_timeout` (25 s, e.g. a persistent obstacle stop), robots not at rest
  within 30 s, or any slot error above tolerance (0.15 m / 0.25 rad) after execution: FROZEN.
Recovery = the operator issues `formation_cli set ... --execute` again (planned from where the robots stand). A local
obstacle stop of one robot only pauses the schedule clock (as in the assembly); everything waits. Re-planning from an
interrupted configuration is not always possible (G15e fault case: no schedule at any anchor); the swarm then stays
FROZEN and still, and the operator can choose another formation (e.g. the column).

## Verification and corrections

After execution: the robots must be at rest (final commands zero >= 1 s, leader odometry, coarse position check), then
every robot within 0.15 m of its slot and 0.25 rad of its heading. Robots outside: up to two correction passes, one
robot at a time, re-planned to its own slot with every other robot as an obstacle; each correction path is checked with
complete footprints before it is driven; the runtime separation guard stays active.
**Static formations only (decision taken during implementation; approved by the owner as Tier 2 acceptance decision 4
on 2026-12-04; parameter
`assembly.static_yaw_tolerance`, default 0.6 rad):** if a robot's position is within 0.15 m and only its heading is off
and cannot be corrected in place (no path between its neighbours - G15e), its heading error up to 0.6 rad is accepted
**provided** the complete footprints of the actual final poses keep >= 0.20 m between robots and >= 0.10 m to
obstacles; the accepted errors and the measured gaps are reported. Heading is formation quality for a static formation,
not collision safety; drivable formations keep 0.25 rad (their followers track the leader's path).

## Static formations

Held in STATIC_HOLD: no robot drives; a navigation goal is cancelled (`cancel all` on the leader's NavigateToPose,
as the fleet monitor does); `SetFormation` and `mission_cli explore start` are refused. Simulation only; the
front/rear ultrasonic sensors are **not** lateral protection; no physical deployment readiness is claimed.

## Drivable targets (column, two teams)

After the slots are reached the existing, tested column verification runs (spacing, creep correction, reseed,
leader-follower activation) and the mission returns to READY: navigation works as before.

## RViz

`/langrobot/mission_markers`: preview / rejected request as ghost footprints (red = slot with a problem, label with
the reason), assigned slots and robot -> slot lines during a transition, planned paths and the robots' scheduled
positions (reservation), phase text with progress.

## Recovery after an interrupted transition: analysis (G15f_uf_fault) and operator procedure

Offline replay of the exact frozen configuration (`validation_logs/20261204/recovery_analysis/replay_fault.py`,
`replay_fault.json`; poses from the fleet monitor at the end of the run, robots did not move after the freeze;
PLANNED results):

| Factor | Test | Result |
|---|---|---|
| anchor | diamond at 0, 1, 2, 3, 4, 6 m ahead | no plan at any anchor |
| priority order | the 4 standard orders + 60 random orders per anchor | no plan |
| target formation | column, two teams, double column from the same poses | no plan |
| control | the same diamond request from a clean 0.8 m column | ASSEMBLABLE (1 m ahead) |

Cause: the **interrupted geometry against the planner's model of robots that have not moved yet**. The fault froze
robots 2 and 3 side by side behind the leader, 0.28 m apart (complete footprints, about 0.5 m between centres). The
planner treats every not-yet-moved robot as an obstacle disc of 0.42 m plus its own 0.265 m clearance, so neither of the
two can leave its start pose and nothing behind them can be planned. Neither the anchor nor the priority strategy is
the cause. Relaxing the inflation for this case would reduce a safety margin: **not done** (needs the owner's approval);
the FROZEN state is preserved.

Operator recovery procedure (simulation; for hardware it would additionally need hands-on rules):
1. Keep the swarm stopped: the transition is FROZEN; additionally press the E-stop if anything is unclear.
2. `formation_cli status`: read the reason and the robots' state; `formation_cli preview --formation column` (and other
   targets) checks whether any re-plan exists from the current poses - previews never move a robot.
3. If a preview is ASSEMBLABLE: `formation_cli set --formation <that> --execute` (explicit operator re-execution).
4. If no preview is assemblable: the configuration cannot be resolved by the software. Simulation: stop and relaunch
   the simulation (fresh deployment and assembly). Hardware (not tested, not claimed): E-stop engaged, robots
   repositioned by hand to a column, E-stop reset, new assembly.
No automatic recovery exists and none is claimed.
