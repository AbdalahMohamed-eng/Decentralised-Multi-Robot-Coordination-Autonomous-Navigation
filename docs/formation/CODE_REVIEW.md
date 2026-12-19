# Formation assembly: code review

Date: 2026-12-19. Branch `feature/formation-assembly`. Review base: **9a8ec34** (the planner as it was
before any Phase B change; the commits after it are reviewed as fixes). Line numbers refer to the
commit that contains this file unless a commit is named.

Labels: everything here is a reading of the code (and, where a number is given, an offline
computation with its result file). Nothing in this file is Gazebo evidence.

## 1. Architecture (data flow)

```
layout (prior_map.deployment, seed 1..5)          ─ spawn poses of the 7 robots in warehouse.sdf
  │
  ▼  feasibility  formation_catalog.build  → shape (slots relative to the leader, drivable flag)
  │               formation_feasibility.slot_problems → slot clearance to the prior map (INFEASIBLE + reason)
  ▼  slot assignment  formation_feasibility.assign_squared (Hungarian on geodesic cost; leader → slot 0)
  ▼  per-robot paths  multi_robot_assembly.plan_paths (Hybrid A*, Ackermann arcs, fwd + reverse)
  │               tried for each PRIORITIES rule ('slot', 'front_first', 'rear_first', 'nearest_first')
  ▼  schedule     multi_robot_assembly.schedule: prioritised space-time reservation, the smallest
  │               start delay (0.5 s steps) that keeps every disc pair ≥ reserve distance
  ▼  verify       formation_feasibility.verify_footprints (chassis rectangles, robots and obstacles)
  ▼  execution    swarm_mission: ScheduledTracker per robot + common schedule clock (clock_rate)
  ▼  hold         probe_assembly.HoldTracker: all robots within 0.15 m (yaw 0.25 / 0.6 rad static)
                  for HOLD_S = 10 s (ground truth)
```

Planner input in the mission: `swarm_mission._on_configure` (swarm_mission.py:1674). Offline mirror:
`assembly_experiment.OfflinePlanner.plan` (same `find_assembly`, same parameters, exact spawn poses).

## 2. Findings

Severity: H = wrong numbers or wrong conclusions possible; M = reproducibility / reporting gap;
L = style or clarity.

| # | Finding (file:line) | Sev | Confirmed? | Fix / status |
|---|---|---|---|---|
| a | `sim_positioning` drew noise from the unseeded module `random` (9a8ec34 `sim_positioning.py:96-98`). Runs were not reproducible. | M | **Confirmed** at 9a8ec34 | Fixed in ad1be89: `seed` parameter (random when < 0, chosen with `secrets`, logged in the node log and readable as a parameter); one `random.Random(f'{seed}|{ns}')` stream per robot (`sim_positioning.py:35-37`). The probe writes it to the manifest (`noise_seed`, probe_assembly.py). **Limit**: the same seed gives the same noise *sequence*, but which sample is current when the plan is made depends on Gazebo timing, so two runs with one seed are not bit-identical. |
| b | The mission planned once from a single pose snapshot (9a8ec34 `swarm_mission.py`: `starts = {rid: world_pose(r)}`). | H | **Confirmed** at 9a8ec34 | Fixed in b0ece5e: `_planner_starts` (swarm_mission.py:1636) averages the readings taken while every robot stands still (median x/y, circular-mean yaw; `planning/robust_input.py`). N = `assembly.planning.pose_samples` (10) over `pose_window_s` (1 s). The poses used are logged in `metrics.planner_input`. |
| c | `schedule()` takes the smallest start delay (0.5 s steps) that clears a hard distance threshold, so a centimetre change in a start pose can change the makespan by tens of seconds. | H | **Confirmed**, with one correction: formation plans do **not** use 0.53 m. `swarm_mission.py:220` and `assembly_experiment.py` use `transition_multi_params`, i.e. gap 0.35 m → disc distance **0.58 m** (`formation_feasibility.py:32,40-43`). 0.53 m is the column-assembly default (`MultiParams`). The user's offline numbers for layout 2 exact poses are reproduced: diamond 68.7 s, column 81.1 s, v 69.1 s (same on 9a8ec34 and HEAD). A second cause is just as important: the Hybrid A* search is discrete, so a different start pose can select a different path and a different priority rule (`formation_feasibility.py:197-207`). | Measured, see OFFLINE_SPREAD.md: `planning_margin` (97481bb) and averaged input + two candidates (b0ece5e, 4b3f799). Result and decision in DESIGN.md. |
| d | `OfflinePlanner.plan` uses the exact spawn poses, so the offline table is a single point, not a forecast. | M | **Confirmed** (`assembly_experiment.py:166`) | The offline spread (`experiment/assembly_plan_spread.py`) reports min/p25/median/p75/max over 20 noisy draws next to the exact-pose value. |
| e | The planned makespan excludes the planning delay between the request and EXECUTING. | M | **Confirmed**: the probe records `planning_latency_s` = time of the first EXECUTING plan state (probe_assembly.py, `state_at['EXECUTING']`), the makespan starts at EXECUTING. | Both numbers are reported (GAZEBO_RUNS.md): planning delay, moving time (EXECUTING → assembled) and assembled time from the request. Two candidates are planned in parallel processes (`planning/candidates.py:33`); with spawn start-up this can lengthen the planning delay, and the Gazebo runs measure it. |
| f | Manifests recorded the git state at sim-ready. | M | **Already fixed before this review** (99a469f): `PROBE_START` is filled at the start of `sc_assemble`, before `wait_ready`, and the manifest uses it (`git_at_manifest_time` is kept for comparison). Remaining gap: the probe starts in parallel with `ros2 launch` (sim_run.sh:46-48), so the record is taken after launch began. | The `assemble` CLI now records git commit, dirty files and the code sha256 list in `request.json` **before** the launch (Phase B item 5). |
| g | row: slot 6 is 0.21 m from the pillar vs 0.27 m required; wedge/circle have no path on some layouts. | H (if hidden) | **Confirmed** for row on layout 2 (`slot 6 at (0.00, -2.40): obstacle clearance 0.21 m < required`; the pillar position is the user's). Per-layout reasons for every formation: OFFLINE_SPREAD.md. | Design limits: reported as INFEASIBLE with the planner's reason, clearances unchanged. |
| h | The positioning noise the mission sees is **not** N(0, 2 cm): `sim_positioning` low-pass filters the fix (alpha 0.2 at 10 Hz, `sim_positioning.py:104-110`). Stationary std ≈ 0.02·√(α/(2−α)) ≈ **0.007 m**, and successive readings are correlated (time constant ≈ 0.45 s). | M | Confirmed by reading | The offline spread uses the raw 2 cm (as asked), so the BEFORE spread is a **pessimistic** model of a one-snapshot plan. Stated in OFFLINE_SPREAD.md. |
| i | Two-candidate planning keeps the **shorter** plan (`planning/candidates.py:18-23`). The reported planned makespan is then the minimum of two draws, which is biased low relative to the time the robots need. | M | Confirmed | Both candidates are logged (`metrics.candidates`); the Gazebo table compares the *chosen* plan with the executed time. Every candidate passes the same footprint and obstacle checks, so the selection does not trade safety. |
| j | `assemble --offline-only` drew its spread from single noisy readings (`cli/assemble.py:99-102`), not the averaged input the mission uses, so its printed spread did not describe the mission. | L | Confirmed | Fixed: the CLI uses the mission's `pose_samples` / `candidates` from the config. |
| k | `--robots` < 7 changes the registry and `num_followers` in generated config files (`cli/assemble.py:67-84`). This path has never run in Gazebo. | M | Confirmed | Not changed; documented as NOT VERIFIED in README limitations. |
| l | `schedule()` greedy search: one robot at a time in priority order, no back-tracking, `max_delay` 400 s (`multi_robot_assembly.py:50,260-305`). It is not optimal and fails when an early robot blocks a later one for > 400 s. The four priority rules are the only fallback. | L | Confirmed | Design limit, documented. |
| m | `TimedPath` keeps a minimum reference speed of 0.02 m/s inside a segment (`multi_robot_assembly.py:156`), so planned times are slightly optimistic at segment ends. | L | Confirmed | Not changed (protected execution behaviour). |
| n | Lint tooling: `ruff` and `mypy` are not installed on this machine and the repo has no `pyproject.toml` (CLAUDE.md §6b expects one). Earlier commits say "ruff clean (E,F,W,B / 110)". | M | Confirmed (`python3 -m ruff`: not found) | Needs the owner's decision (installing packages is a download). Until then flake8 (pycodestyle + pyflakes) is the stand-in, which does not cover ruff's B rules. |
| o | No CI configuration in this repo (`.github/` absent). | M | Confirmed | Not added in this branch (needs the owner's decision on where CI runs: the `mine` repo's `main` is a different history). |
| q | The CLI accepts spacing in (0, 10] m with a 0.53 m floor (`assembly_params.py:12-14`), but the catalogue builds only what its own limits allow: every spacing parameter is limited to [0.5, 3.0] m (`formation_catalog.py:64-66`) and a shape is refused when two centres are closer than `min_clearance` 0.70 m or two chassis closer than 0.20 m (`formation_catalog.py:26,58`). So 0.53 <= spacing < 0.70 and 3.0 < spacing <= 10 pass the CLI and come back INFEASIBLE (exit 3) with the catalogue's reason, e.g. `spacing = 10.0 m outside [0.5, 3.0]` (docs/formation/cli_tests_offline.txt). Circle uses the radius instead of the spacing, so its upper limit differs. | M | Confirmed (offline, 2026-12-19) | **Fixed** (owner decision 2026-12-19): the CLI range is now [0.70, 3.0] m, taken from the catalogue (`assembly_params.py`; test `test_spacing_limits_are_the_catalogue_limits`). Six combinations inside the range are still refused by other catalogue limits and reported INFEASIBLE (README, Limitations). |
| p | xwd screenshots: 24 bpp GL dumps were decoded as 32 bpp (sheared images, black strip). | H for evidence | Fixed in ba584c5 (`xwd_image.py:31-39`); synthetic 24-bit header test with padded `bytes_per_line` already in `test/test_xwd_image.py`. | Confirmed in the tree. |

## 3. Not reviewed / out of scope

Protected components (follower controller, safety supervisor, fleet monitor, Nav2 configs, robot model,
hardware plugin, submodules) were read only where the data flow passes through them; nothing in them
was changed. `swarm_mission.py` was changed only in the planner-input path (`_planner_starts`,
`_on_configure`), which is the assembly entry point named in the task.
