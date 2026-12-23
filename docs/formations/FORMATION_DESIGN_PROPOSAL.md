# LangRobot — universal formation system: inspection, baseline and design proposal

Status: **approved by the owner on 2026-12-04 with amendments (§5)** — phases 1–3 of the formation programme. The
amendments in §5 take precedence over anything above them. The seven deliverables in `docs/formations/` are written as
the phases complete.

## 1. Inspection (phase 1): what exists today

| Part | File | What it does today |
|---|---|---|
| Geometry | `formation_geometry.py` (219 lines) | 5 numbered shapes (0 column, 1 grid, 2 circle, 3 two teams, 4 three abreast) as slots in the **leader's path coordinates** (`s` m behind along the path, `d` m left). Leader = slot 0 at (0, 0). Limits: centre distance ≥ 0.70 m, lane spacing ≥ 0.75 m, width ≤ 1.8 m, depth ≤ 7.5 m. Assignment `assign()` sorts robots by position (not a cost) |
| Transition FSM | `formation_logic.py` | on-path transitions while driving (followers ramp their `s` offsets); side lanes refused for motion ("not yet movable", R-6) |
| Manager node | `formation_manager.py` | service `/langrobot/set_formation` (`SetFormation.srv`, numeric id + fixed parameter fields, `dry_run`), latched `FormationStatus`, `FormationAssignment` at 10 Hz, corridor check on the SLAM map (B-29: refuses in practice, owner deferred the next fix on 2026-12-04). Never publishes velocities |
| Static assembly | `swarm_mission.py` + `multi_robot_assembly.py` + `assembly_planner.py` | world-frame slots at the rendezvous; Hungarian assignment on obstacle-aware geodesic cost; Hybrid A* (Ackermann arcs, forward + reverse, two-disc footprint); space-time reservation so robots move **simultaneously** with a proven minimum disc distance (0.53 m centre-to-centre of discs: 2 × 0.115 + 0.30 gap); sequential fallback; runtime hold below 0.38 m. Only formations **without side lanes** are accepted (`_select_formation`) |
| Map for assembly | `prior_map.py` | **simulation-only** obstacle map rasterised from the world SDF (followers have no mapping sensors; A8) |
| CLI | `formation_cli.py` | `formation_cli <number> [--spacing …] [--dry-run]`, `status`; `mission_cli assemble <number>` for assembly |
| Visualisation | `formation_visualizer.py` | slots / offsets markers in RViz |
| Tests | `test_formations.py` (50), `test_multi_assembly.py`, `test_swarm.py` …; Gazebo `form_*`, `demo_*` scenarios | |

Robot constants verified in the sources: wheelbase **0.23529 m** (`base.xacro`, `controllers.yaml`), maximum steering
**0.373302 rad** (`controllers.yaml`) → kinematic minimum turning radius **0.601 m**; Nav2 Smac
`minimum_turning_radius` **0.80 m**; chassis box **0.34 × 0.155 m** (`base.xacro`; with wheels the geometry file uses
0.20 m width); planner footprint two discs r = 0.115 m at ±0.085 m.

## 2. Baseline and existing defects relevant to this programme (phase 2)

| # | Finding | Class |
|---|---|---|
| F-1 | Formation **changes while driving** are refused in Gazebo by the SLAM corridor check (B-29, next option deferred) | open defect (owner decision) |
| F-2 | Formations with side lanes can be validated but neither assembled nor driven (R-6): the ultrasonic sensors look only forward/backward, so a robot in a side lane has no protection against a neighbour beside it while the formation moves | limitation (by design) |
| F-3 | Two separate assignment methods: `formation_geometry.assign` (ordering) for on-path transitions, Hungarian on path cost for assembly | technical debt |
| F-4 | Operator interface is numeric only (`SetFormation.srv` fixed fields); no names, angles, team sizes, orientation, custom positions | gap (this programme) |
| F-5 | Width limit 1.8 m is global; most requested shapes (row of 7 = 4.2 m, V, cross, circle) exceed it although they could be **assembled** in open space | limitation (driving rule applied to static shapes) |
| F-6 | Assembly uses the simulation-only prior map: results transfer to hardware only with a prior map + positioning (R-9) | limitation |
| F-7 | Gazebo time: one assembly ≈ 7 min wall (RTF 0.27) | constraint for benchmarking |

The baseline (182 → 185 unit tests, Gazebo formation runs `G13/G14_form_*`, `D2` two-teams assembly PASS) is the
stabilisation result in `docs/engineering/TEST_RESULTS.md`.

## 3. Design (phase 3)

### 3.1 Three feasibility levels — never confused

| Level | Meaning | Decided by |
|---|---|---|
| **GEOMETRY_VALID** | shape generated, every slot pair ≥ minimum clearance, footprints do not overlap, parameters in range | generator (pure geometry) |
| **ASSEMBLABLE** (static) | at a given place in a given map, every slot is free with clearance, reachable by an Ackermann path, and the multi-robot planner finds a collision-free schedule (simultaneous or sequential) from the robots' actual poses | existing assembly planner |
| **DRIVABLE** (moving) | the formation can follow the leader's path: all followers in the leader's lane (no side lanes), leader front-most | existing rule |

A formation is reported with the highest level it reached and the reason it stopped there (affected slots, limiting
constraint, alternatives).

### 3.2 Data model

* `FormationSpec`: `type` (name), parameters (typed, with units and ranges), `orientation` [deg], `leader_slot`,
  `team_sizes`, `empty_cells` (grid), `scale`, `min_clearance`, `frame` (`leader` = the leader's pose at the request,
  or `rendezvous`).
* Generator → `Shape`: slots in the **formation frame** (x forward, y left, leader slot at the origin), each slot with
  heading, team label and index. The existing path-coordinate slots (`s = −x`, `d = y`) stay valid for drivable shapes,
  so the follower controllers and the transition FSM keep working unchanged.
* Identity is separate from geometry: permanent robot ID (1–7, registry) → slot index → team → role. Slots change,
  IDs never.
* Registry by **name**, with the existing numbers 0–4 kept as aliases (backward compatible).

### 3.3 Catalogue (7 robots; all generated, then validated)

single column · double column · triple column · horizontal row · rectangle · square/grid (rows × cols with
configurable empty cells: 2 × 4 = 8 cells for 7 robots) · V · inverted V · diamond · wedge · circle · semicircle ·
staggered · echelon left · echelon right · arrow · cross (arm lengths configurable) · two teams front-and-back ·
two teams side-by-side · three teams (e.g. 2/2/3) · custom (JSON/YAML file of positions).
Expected outcome, stated now so it is not mistaken later: only the single column and front-and-back two teams are
DRIVABLE; the others can be at most ASSEMBLABLE, and several (row of 7 = 4.2 m wide, cross, large circles) will not
fit in the warehouse aisles at all.

### 3.4 Feasibility checks (geometry + physics)

duplicate / overlapping slots (oriented chassis rectangles), clearance ≥ configurable minimum (default 0.70 m centres,
0.30 m footprint gap), dimension limits, slot headings vs. Ackermann turning radius (0.60 m kinematic, 0.80 m planner),
obstacles and clearance in the map, reachability (planner), path crossings and assembly order (reservation), and for
DRIVABLE: lanes, leader position, turn-radius and speed caps (existing rules).

### 3.5 Assignment

One method for all cases: Hungarian assignment on the planner's obstacle-aware cost (existing `assign_slots`), leader
ID 1 fixed to the leader slot, ties broken by robot ID → deterministic for identical inputs. Team formations keep team
membership configurable (`--team-a 3 --team-b 4`).

### 3.6 Execution and transitions

* **Assembly / transition = stationary re-assembly** with the existing multi-robot planner from the robots' current
  poses to the new world slots (simultaneous only when the reservation proves the separation; otherwise sequential).
  Supervisors, E-stop and fleet health stay in charge; a fault freezes the schedule and needs explicit recovery
  (existing behaviour).
* On-path transitions while driving stay in the formation manager unchanged (column spacing changes; blocked by B-29).
* The **formation manager** validates, previews, assigns and requests execution; the **mission node** remains the only
  executor of assembly motion (it already owns the planner and the tracker). No new node publishes velocities.

### 3.7 Interfaces

* New typed service `ConfigureFormation.srv` (`type` string, typed parameter fields, `float32[] custom_x/custom_y/
  custom_yaw`, `uint8[] team_sizes`, `orientation_deg`, `leader_slot`, `action` = PREVIEW | VALIDATE | EXECUTE) →
  response: level reached, per-slot positions, assignment, per-slot problems, alternatives.
* `SetFormation.srv` unchanged (old numeric CLI keeps working).
* Benchmark results: CSV/JSON files (raw trials + configuration), not ROS messages.

### 3.8 CLI

`formation_cli list | set | preview | custom | status | benchmark` with argparse sub-commands, units in help,
validation before anything is sent; `set` without `--execute` is a preview. The old `formation_cli <number>` form is
kept.

### 3.9 RViz

Extend `formation_visualizer`: current poses, desired slots (ghost footprints), assignment lines, planned paths
(colour = robot ID), team colours, failed / unreachable slots in red, transition progress text.

### 3.10 Benchmark (two tiers, honest about what each tier measures)

* **Tier 1 — planner benchmark (no Gazebo, fast).** The real generator, feasibility checker, assignment and
  multi-robot planner on the three environment maps, for every formation × spacing set × orientation × start
  distribution × seed (e.g. 10 seeds). Measures: feasibility rate, rejected configurations, unreachable slots,
  planning time / iterations / CPU / memory, planned makespan, total and maximum path length, path efficiency,
  minimum planned separation and obstacle clearance. **Labelled as planned, not executed.**
* **Tier 2 — Gazebo trials.** Executed assembly and transitions for the ASSEMBLABLE formations: slot errors, spacing
  errors, stability, verification time, executed time and distance, speeds, minimum distances, E-stops / safety
  interventions, failures. At ~8–12 min wall per run, 3 seeds × 2 environments × ~10 formations ≈ 60 runs ≈ 10–12 h.
* **Ranking:** any collision, contact or separation violation → **rejected**, never a penalty. Remaining
  formations: per-metric rankings (mean ± sd, min, max over trials) and a weighted score with weights in a YAML file;
  "best for narrow / open / dense / fast assembly / low distance / stability" from measured results only.
* **Environments:** narrow aisles = `warehouse.sdf` (existing); open area = `validation_flat.sdf` (existing); obstacle-
  dense = a new seeded world variant generated from `validation_flat.sdf` with box obstacles (the prior map must
  contain the obstacles, so they go into the SDF, not spawned at run time).

## 4. Decisions put to the owner (all approved, see §5 for the amendments)

| # | Decision | Recommendation |
|---|---|---|
| 1 | Formations with side lanes: allow **static assembly** (robots drive to the slots with the proven planner and hold; the formation is not driven). Moving formations with side lanes stay a next-phase item (side perception) | approve static assembly |
| 2 | Transitions = **stationary re-assembly** by the mission node's existing planner (simulation prior map); on-path transitions unchanged | approve |
| 3 | New service `ConfigureFormation.srv`; `SetFormation.srv` kept | approve |
| 4 | Leader position configurable only for static formations; drivable formations keep the leader front-most | approve |
| 5 | Benchmark = Tier 1 (all formations, planned) + Tier 2 (Gazebo, executed, ~60 runs / ~10–12 h); more Gazebo trials only with more machine time | approve the budget or set another |
| 6 | New generated world `factory_dense.sdf` (seeded obstacles) for the obstacle-dense condition | approve |

Nothing in this proposal changes the leader's navigation, the follower controllers, the safety supervisors or the
fleet monitor. B-29 stays deferred as decided.

## 5. Owner's approval and binding amendments (2026-12-04)

1. **Side-lane formations: static assembly and holding, simulation only.** Never classified DRIVABLE. Complete-
   footprint collision checking (oriented chassis rectangles, not centre distances only), obstacle clearance and
   space-time reservations are enforced. The front/rear ultrasonic sensors are **not** counted as lateral protection.
   No claim of physical deployment readiness.
2. **Transitions = stationary re-assembly** through the existing mission node and assembly planner. Preconditions,
   all checked before anything moves: navigation stopped (no active leader goal, every robot standing still), swarm
   RUN, every robot HEALTHY. Safety supervisors keep final authority. A fault freezes execution; it continues only
   after explicit operator recovery (E-stop reset + resume), never by itself.
3. **`ConfigureFormation.srv`** added; `SetFormation.srv` and the old numeric CLI preserved. Custom coordinates in
   `float64`; every array length and parameter validated (finite, in range, consistent sizes).
4. **Leader position** configurable for static formations only; moving formations keep the leader at the front.
5. **Benchmark:** Tier 1 covers the complete catalogue. Tier 2 (~60 Gazebo runs): candidates chosen from documented
   Tier 1 feasibility results, existing column and two-team formations included as controls, the exact trial matrix
   published (`FORMATION_BENCHMARKING.md`) **before** execution. Three seeds = initial comparison, not conclusive
   statistics. Any collision or minimum-separation violation rejects the result.
6. **Environments:** `warehouse.sdf` and `validation_flat.sdf` kept for regression and comparison. New reference
   environment **`factory.sdf`**; **`factory_dense.sdf`** generated from it with reproducible seeded obstacles. The
   factory is the future digital-twin reference: its complete geometry is not given to algorithms in experiments that
   must map from scratch (exploration uses only the SLAM map; the prior map is used only by assembly, as today, and
   is labelled as known-map information).

Additional constraints: B-29 stays deferred; leader navigation, follower controllers, safety supervisors and the fleet
monitor are not modified by this programme; no moving side-lane formations; existing functionality preserved; nothing
committed or pushed. Architectural conflicts or new safety issues are reported before any change outside this scope.

### 5.1 Resulting component responsibilities

* `formation_catalog.py` (new, pure Python): catalogue, parameter validation, slot generation in the formation frame,
  custom-file parsing, GEOMETRY_VALID checks with oriented footprints, DRIVABLE classification.
* `formation_feasibility.py` (new, pure Python): ASSEMBLABLE checks on a given map and robot poses (slot clearance,
  reachability, Hungarian assignment, multi-robot schedule with reservation) using the existing planner modules.
* `formation_manager` (existing node): hosts `/langrobot/configure_formation`; answers GEOMETRY-level questions itself;
  forwards map-level preview and EXECUTE to the mission node (same service type on
  `/langrobot/mission/configure_formation`); keeps the existing on-path transitions unchanged.
* `swarm_mission` (existing node): the only executor; checks the transition preconditions; re-assembles with the
  existing planner/tracker; refuses navigation goals while a static-only formation is held (goals are cancelled through
  the existing Nav2 action interface, the navigation stack itself is not changed).
