# Tier 2 engineering review: A-02, A-03, C-04, A-04

Evidence: `~/ackermann_ws/validation_logs/20261204/T2_uf_session_factory_S01_s1`, `..._S02L_s1` (result.json,
launch.log), mission reports `~/.ros/langrobot_missions/20261204_105725/` (S01) and `20261204_120302/` (S02L),
Tier 1 `benchmark_results/tier1_reduced_20261204/audit.json`, offline replay
`validation_logs/20261204/recovery_analysis/`. **No change has been made to planner inflation, footprint dimensions,
clearance thresholds, safety limits or robot-control behaviour; every change below is a proposal for the owner.**

## Common mechanism of A-02, A-03, C-04

* The three refusals carry the identical message: `no path for robot 3 to slot 1` (robot 3 = follower_2, column slot 2),
  at all six anchors (0, 1, 2, 3, 4, 6 m ahead) and in all four priority orders (the message names the last order tried,
  `nearest_first`).
* `plan_paths` (multi_robot_assembly.py, unchanged) plans robots one after another; every robot not yet planned is an
  obstacle disc of **0.42 m** at its start pose, plus the planner's own clearance **0.265 m** (disc 0.115 + margin
  0.15). A robot whose neighbours stand closer than 0.685 m (centre to disc centre) has almost no free space, and an
  Ackermann robot (turning radius 0.75 m in the planner) cannot leave a line sideways.
* The real assembled column is not exactly 0.8 m: S02L column gaps (mission estimate, `assembly.json`) **0.750, 0.845,
  0.770, 0.814, 0.803, 0.791 m**; S01 0.781, 0.820, 0.810, 0.778, 0.791, 0.817 m. All inside the column verification
  tolerance (+-0.15 m).
* Tier 1 found the same mechanism at planning level: with +-3 cm start noise one seed in four could not start any
  transition from a column (FORMATION_RESULTS.md §3.3), and the offline replay of G15f showed the same blockage for two
  robots 0.28 m apart (FORMATION_TRANSITIONS.md).
* The starting poses used by the mission at each refusal were not logged, so the exact geometry cannot be replayed
  offline. **Root cause: established as the planner's start-obstacle model against real column spacing (consistent
  evidence from three Gazebo cases, Tier 1 and the replay); the specific geometry of each case is not reproduced.**

## A-02 - column -> two_teams (S01, factory)

| | |
|---|---|
| Evidence | refused at preview after D-02, with the column at about (3, 16) facing west near the north-west corner of zone A; nothing moved; alternatives offered: two_teams at scale 0.9, column, staggered, double_column, grid (slot check only, not planned) |
| Likely cause | common mechanism; the place adds constraints (west wall 3 m ahead of the leader, north wall 4 m away: the anchors ahead are limited). Tier 1 planned two_teams as feasible from a column only at the rendezvous (open, 3/4 seeds) |
| Solution options (owner) | (1) transitions only from the rendezvous / a defined open "transition area" (operational rule, no code); (2) spacing control before a transition: the existing creep correction or a column re-verification with a tighter spacing tolerance (e.g. +-0.05 m) before EXECUTE; (3) planner: model a not-yet-moved robot by its footprint (two discs) instead of a 0.42 m disc, or plan front robots first with the rear ones still waiting - changes a collision model, needs Tier 1 + Gazebo re-validation; (4) a staged transition: column first drives forward to open the gaps, then re-assembles |
| Safety implications | none observed: refusal before motion. Options 2-4 change where robots go; option 3 changes a collision model and must keep the complete-footprint verification and the runtime guard unchanged |
| Validation required | log the start poses with every FormationPlan; offline replay of the refused cases; Tier 1 re-run of transitions from columns with measured spacing distributions; Gazebo A-02 repeat from the rendezvous |

## A-03 - column -> diamond (S02L, factory)

| | |
|---|---|
| Evidence | refused at preview directly after the column assembly at the rendezvous (column gaps 0.750 / 0.845 / 0.770 ... m); nothing moved; the same request was planned in Tier 1 (3/4 seeds); in Gazebo the diamond was reached only from interrupted configurations (G15f E-stop recovery, Tier 2 E-02 recovery), never from a clean column |
| Likely cause | common mechanism: robot 3 (follower_2) stood 0.845 m behind follower_1 and 0.770 m in front of follower_3; the first gap (leader - follower_1) was 0.750 m |
| Solution options | as A-02 (options 2-4); in addition: try the rotated alternatives the system already lists (diamond at 90 / -90 / 180 deg; slot check passed, not planned) - operational, no code |
| Safety implications | none observed |
| Validation required | as A-02; plus a repeat of A-03 after a spacing-corrected column (option 2) |

## C-04 - double_column -> column (S02L, factory)

| | |
|---|---|
| Evidence | preview **PREVIEW_READY** (column 4 m ahead, priority `slot`, planned 24.5 s, planned min footprint gap 0.374 m); the EXECUTE re-plan seconds later: refused in every anchor and order; nothing moved; operator procedure (column preview) then also refused -> session stopped (A-06, C-05 BLOCKED) |
| Likely cause | the double_column is two lanes 0.8 m apart: robot 3 is boxed by its lane neighbours as in the column. The plan is at the edge of feasibility, so the 2 cm positioning noise between preview and execute (different start estimates) flips the result. Preview and execute are independent plans by design (the robots may have moved) |
| Solution options | (1) execute the previewed plan if the robots have not moved more than a threshold since the preview (re-verify instead of re-plan) - changes the execution procedure, needs approval and a stale-plan safety rule; (2) a feasibility margin: accept a preview only if it also plans with perturbed start poses (robustness check) - stricter, fewer accepted previews; (3) the spacing / planner options of A-02 |
| Safety implications | option 1 must re-check starts, footprints and the separation guard before motion; option 2 only refuses more |
| Validation required | offline: plan repeatedly with start poses perturbed by the measured noise (2 cm) to quantify the flip rate; Gazebo: repeat C-04 |

## A-04 - executed outline gap 0.177 m vs planned >= 0.20 m (S02L, column -> cross)

| | |
|---|---|
| Evidence | planned: makespan 18.2 s, min complete-footprint gap 0.36 m, min disc distance 0.581 m. Executed: 40.6 s; follower_2 (ID 3) max cross-track **0.372 m**, max schedule lag 0.172 m (estimates), travelled 5.66 m (others 1.0-2.6 m); it ended 0.18 m / 0.57 rad off its slot -> one correction pass (re-planned alone, checked with complete footprints against the standing robots, driven at 0.2 m/s). Ground truth: min outline gap **0.177 m** (follower_2 - follower_5); the runtime guard's own disc distance never fell below 0.411 m (> 0.38 m), so it did not trip; final slot errors <= 0.031 m / 0.014 rad; no contact |
| Likely cause | tracking deviation of one robot (follower_2) on a long path with cusps, combined with the 2 cm positioning noise in the tracker's feedback. The probe recorded only the minimum gap, not its time, so it cannot be said whether the 0.177 m occurred during the schedule or during the correction drive. The guard uses footprint discs on estimates; the discs do not cover the chassis corners (~2 cm, FORMATION_FEASIBILITY.md), so the guard can stay above 0.38 m while the true rectangles are 0.177 m apart |
| Solution options | (1) diagnostics first: record the time and pair of the minimum gap and the per-robot cross-track over time; (2) tracking: slower reference speed or tighter cross-track handling for long / cusped paths (robot-control behaviour - owner); (3) a runtime check on complete rectangles in addition to the disc guard (stricter, owner); (4) make the correction pass wait until the tracker is settled |
| Safety implications | executed clearance can be lower than planned; the 0.10 m hard limit held (0.177 m). The disc guard alone does not bound the rectangle gap; any change must not weaken the guard |
| Validation required | instrumented Gazebo repeats of column -> cross (several seeds) with time-resolved gap / cross-track logs; compare executed and planned clearance distributions |
