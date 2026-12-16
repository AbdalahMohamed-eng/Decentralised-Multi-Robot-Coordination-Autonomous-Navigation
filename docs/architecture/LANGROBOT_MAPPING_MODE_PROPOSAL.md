# LangRobot mapping mode: architecture proposal (task 5.1)

Status: **APPROVED by the owner on 2026-12-16** with every recommendation in section 6 (D1-D11), including the
protected-component changes of section 4 for mapping mode only. Development starts outside the live tree in
`~/ackermann_ws/mapping_dev/`.
Date: 2026-12-16. Simulation only: Gazebo results are never evidence of physical safety.

## 1. Proposal in short

- n robots (1, 2, 4, 7) form k teams. Each team is today's `column`: a leader with LiDAR, SLAM and Nav2, and followers that track the leader's driven path.
- Every robot gets a LiDAR. **Recommended:** leaders run SLAM Toolbox; followers localise with AMCL on their team leader's live map (decision D1).
- **The map is unknown** (owner's rule). Only what the robots sense is used to plan, check or decide; the true map is for scoring after a run.
- Start poses relative to each other are known, so one frame `map` covers all teams and our own node merges the team maps.
- A new mapping coordinator divides frontiers between the team leaders. A central solver that also plans the paths is compared in section 3.9.
- Follower controller, safety supervisor, fleet monitor and leader-state publisher run **unchanged in code**, one instance per robot or per team, with topics remapped.
- `sim_positioning` is not started. Ground truth is used for evaluation only.
- The existing modes stay as they are.

## 2. What exists today (checked in the code)

| Fact | Where |
|---|---|
| Only the leader has a LiDAR, SLAM and Nav2 | `formation_sim.launch.py` (`enable_lidar` only if leader) |
| Followers get `map -> odom` from noisy Gazebo pose | `sim_positioning.py`, via `/langrobot/<ns>/map_to_odom` |
| The leader namespace must be `leader`; Nav2 namespace and frames are fixed to it | `formation_sim.launch.py`, `leader_nav.launch.py` (`NS`), `leader_nav2_params.yaml` |
| The registry requires exactly one leader | `robot_registry.py` |
| Team-level topics are absolute names (`/langrobot/...`), so ROS remaps can separate teams | follower controller, supervisor, fleet monitor, leader-state publisher |
| Teammates enter the leader's costmaps as a cloud; the scan given to SLAM is masked around followers | `teammate_scan_filter.py` |
| Frontier selection is a pure function that returns a goal and cost for every frontier it can reach | `frontiers.select_goal` |

## 3. Design

### 3.0 Unknown map

Mapping-mode nodes get no `world_file` and never call `load_prior_map` or `parse_sdf_obstacles`; a unit test checks this. The launch passes the world to Gazebo only. (`frontiers.py` imports `geodesic_distance` from `prior_map.py`, which is a pure function on a given grid.)

Today `swarm_mission.py` and the swarm launch do use the prior map:

| Today's use of the prior map | In mapping mode |
|---|---|
| Random spawn and rendezvous check (`prior_map.deployment`, `validate_rendezvous`) | Not used: the experiment places a column in the depot; there is no rendezvous |
| Follower assembly: Hybrid A* paths, reachability, creep-correction straight check | No assembly phase |
| Universal-formation planning and obstacle checks (`formation_feasibility`, `footprint_obstacle_gap`) | Formations are off; column only. Adding them later means building their grid from the SLAM map, with unknown = obstacle |
| Coverage in the mission report | Scoring only, after the run, by `mapping_dev/measure` |

No exploration boundary is set (`exploration.bounds` would be knowledge of the hall size), and the merged map grows from the team maps instead of having the hall's size.

### 3.1 Teams, n and k

```bash
ros2 launch langrobot_bringup mapping_sim.launch.py n:=7 k:=2 seed:=1 world:=<rack_main.sdf>
```

- The roster is the first n entries of `robots.yaml`, cut into k consecutive groups of near-equal size (7 and 2: 4+3; 7 and 4: 2+2+2+1). The first robot of each group leads it.
- Namespaces and permanent IDs do not change, so team 2 may be led by `follower_4`. The launch generates one registry file per team with the roles set.
- k = 1 is a convoy, k = n is fully dispersed (teams of one, no follower controllers).
- Start poses come from `mapping_dev/worlds/rack_sites.json`, `[n][seed]`: one column in the depot, leader of the whole line first, 0.8 m apart. Followers therefore start on their slots and **no assembly phase is needed**; `swarm_mission` is not used.
- With k > 1 a rear team's leader starts behind the team ahead. The coordinator releases teams front to back, each once the tail ahead is at least 1.5 m from its start (proposed value). That wait is part of the measured time.

### 3.2 Frames and localisation

```
map --static, known relative start pose--> <leader>/map   (team SLAM map frame)
<leader>/map --SLAM--> <leader>/odom --> <leader>/base_footprint
<leader>/map --AMCL--> <follower>/odom --> <follower>/base_footprint
```

`map` is the start pose of team 1's leader, as in today's modes. Robots are told their start poses relative to it, not world coordinates. Scoring places `map` in the world after the run.

A new `localisation_bridge` composes the static transform with AMCL's and publishes `/langrobot/<ns>/map_to_odom` in `map`. This is the topic the follower controller already reads in `external` mode.

The bridge **must stop publishing** when the follower's scan is stale or AMCL's covariance is too large. AMCL keeps re-broadcasting its last transform, so without this check a lost follower would still look localised. With it, the controller stops after 1 s and the robot reports `NOT_LOCALIZED`, which holds its team.

| Follower localisation | For | Against |
|---|---|---|
| **AMCL on the team map (recommended)** | Same frame as the leader's trajectory; cheaper than SLAM | Followers add nothing to the map while driving. AMCL accepts map updates (`first_map_only: false`), but its behaviour on a growing map is **untested** |
| Own SLAM Toolbox per follower | Each robot is an independent mapper | Two independent estimates drift apart. The follower tracks a path recorded in the *leader's* estimate, with a 0.5 m cross-track limit and about 0.46 m bumper gap |
| Wheel odometry | Free | Already measured to fail: 0.04-0.25 m drift after about 30 m and a contact (`sim_positioning.py`) |

If follower maps are wanted as data, record the follower scans and odometry and run SLAM on them offline. That costs no live CPU.

### 3.3 SLAM

One `async_slam_toolbox_node` per team, in the leader's namespace, with `ackermann_bringup/config/slam.yaml` unchanged and overrides at launch: `map_frame: <ns>/map`, `odom_frame: <ns>/odom`, `base_frame: <ns>/base_footprint`, `scan_topic: /<ns>/scan_filtered`, `map_name: /<ns>/map` (the default is the shared `/map`). `/tf` stays shared, as for Nav2 today.

### 3.4 Map merging

| Option | Verified for Humble | Not verified |
|---|---|---|
| **A. Independent team maps, merged by our own node using known start poses (recommended)** | SLAM Toolbox 2.6.10 is installed. `mapping_dev/measure/metrics.to_truth_frame` already resamples a map by a known pose | Merged-map quality under drift |
| A2. Third-party `multirobot_map_merge` (m-explore-ros2) | Its README names Humble and a known-initial-poses mode, and says there are no binaries | Not built here. The README ties its merge logic to another SLAM package and puts SLAM Toolbox support on an experimental branch |
| B. SLAM Toolbox decentralised multi-robot mode (robots exchange localised scans) | **Not available as installed:** no such node or file in the Humble package, and the `humble` README does not mention it. It is documented on the upstream `ros2` branch, which also requires known start poses | Whether it can be back-ported to Humble. The upstream document names no distribution |
| C. `merge_maps_kinematic` (installed) | Merges serialised pose graphs that are placed by hand in RViz | Not suited to unattended live runs |

Option A: the node publishes `/langrobot/merged_map` in `map` at 1 Hz. A cell is occupied if any team map says so, else free if any says so, else unknown. This rule keeps every ghost wall, so evaluate each team map as well as the merged one. Saving uses `frontiers.write_map`.

Relative start poses are taken as exact (decision D4). This is optimistic and must be stated in the thesis.

### 3.5 Dividing frontiers

A new `mapping_coordinator` node, using `frontiers.py` and `mission_logic.ExplorationSupervisor` unchanged:

1. When a team is free, call `select_goal` on the merged map with that leader's pose. All other robots are passed as `teammates`; frontiers near goals already given to other teams are skipped.
2. If several teams are free, assign by minimum total cost (teams x frontiers, `linear_sum_assignment`), with a minimum distance between goals (proposed 4 m).
3. Check the plan with that leader's `compute_path_to_pose` and `path_is_safe`, then send `NavigateToPose`.
4. Keep the blacklist and failure counts per team. The run ends when no team has a goal in 3 consecutive cycles, or on the time limit.

While a leader is waiting for its column (`leader_wait`), it does not move, so Nav2's progress checker (5 s) starts recoveries and can abort the goal. The coordinator must not count that as a failed frontier; it re-sends the goal.

### 3.6 Robots seeing each other

The LiDAR plane (about 0.21 m) passes above the chassis, so a scan shows another robot only as its 7 cm LiDAR cylinder.

| Option | Verdict |
|---|---|
| **Shared poses as a costmap cloud (recommended)**: today's method, extended to all robots | No model change; includes localisation error |
| A mast on each robot at LiDAR height | Changes the robot model, and the real robot would need it too |
| Ultrasonic range layer in Nav2 | More Nav2 configuration; short range |

A new `team_obstacles` node, for each team leader: (a) publishes `/<ns>/teammates_cloud` with the footprints of **all** other robots (own followers and other teams) within 5 m; (b) masks the same robots out of the scan given to SLAM, so they are not mapped as walls. `teammate_scan_filter` is not changed.

The cloud must be published in the **receiving leader's base frame**. Nav2 measures marking range from the cloud frame's origin, and today's cloud is in `map` (see section 7).

### 3.7 Navigation stack and compute

Machine: i5-1135G7 (4 cores, 8 threads), 16 GB, Iris Xe. It also has an NVIDIA MX350, but only the `nouveau` driver is loaded, so plan as if there is no NVIDIA GPU.

Full Nav2 is needed only on team leaders: k stacks, not n. Followers need none.

| Nav2 per dispersed leader | Comment |
|---|---|
| **Same stack as today, minus `smoother_server` and `waypoint_follower` (recommended)** | The behaviour tree calls neither. Same planner and controller for every k, so k is the only variable |
| Planner plus Regulated Pure Pursuit instead of MPPI | Cheaper, but a new controller to validate, and results stop being comparable with the column work |
| Composed Nav2 in one process | Saves memory; harder to debug. Keep in reserve |

Cost figures:

| Item | Value | Source |
|---|---|---|
| Real-time factor, 7 robots, 15 render cameras | 0.268 | `PERFORMANCE_AUDIT.md` (render-bound) |
| One Nav2 stack (8 processes) | about 410 MB, 0.5-0.6 of a core | one `ps`/`top` sample of the run active today (warehouse, 7 robots); not a benchmark |
| SLAM Toolbox | 66 MB, 4 % of a core | same sample, small early map; will grow in a 40 x 28 m hall |
| Python node | about 75 MB, roughly 10-30 % of a core | audit and same sample |

Estimates for 7 robots, **not measured**:
- Render cameras rise from 15 to 21 (six more LiDARs), so the real-time factor may fall to about 0.2 or lower.
- k = 7 uses about 8-10 GB of RAM in total. It should fit in 16 GB.
- k = 7 adds six Nav2 stacks, six SLAM instances and about a dozen Python nodes. CPU may then limit, not only rendering.
- At a real-time factor of 0.2, every 10 simulated minutes take 50 wall minutes. The ten (n, k) pairs (1/1, 2/1, 2/2, 4/1, 4/2, 4/4, 7/1, 7/2, 7/4, 7/7) x 5 seeds x 3 scored layouts give 150 runs: **about 125 hours per 10 simulated minutes of run length.**

Compare teams in simulated time. Record the real-time factor and missed control-loop warnings in every run: an overloaded Nav2 behaves differently at large k and would confound the result.

### 3.8 Safety supervision

| Layer | Mapping mode |
|---|---|
| Ultrasonic supervisor | One per robot, as today; still the only publisher to `cmd_vel_stamped`. Followers also get `required_scan_topic`, so a lost LiDAR stops the robot and holds its team |
| Supervisor parameters | The leader's `brake_decel: 0.8` is keyed to robot ID 1. A generated copy of `ultrasonic.yaml` gives it to **every** team leader |
| Fleet monitor | One per team, with that team's registry. A fault holds that team only (D5). It and the leader-state publisher run in namespace `/langrobot/team_<i>/`; two with the same full name would be held as duplicates |
| E-stop | `/langrobot/estop` stays global and reaches every supervisor and monitor |
| Resume | Each held team needs its own operator resume and code. An unattended run with a latched hold is recorded as failed |
| Coordinator heartbeat | One per team, `require_coordinator: true` |
| Between teams | Costmap cloud, leader LiDAR, ultrasonic stops. The follower's gap check sees only its own team. The coordinator cancels the lower-priority team's goal if two teams come closer than a set distance |

A forward-only column cannot undo a head-on meeting, for example in the 1.2 m aisle. The column backup lives inside `swarm_mission` and is not part of this proposal (D7). Software stops are not safety-rated.

### 3.9 Option under evaluation: a central solver

The owner's idea: one node holds all information and the merged map, and finds the paths. Sections 3.4 and 3.5 already centralise the map and the frontier assignment. The open question is **who plans the paths**. Robots keep their own SLAM or localisation, path following and ultrasonic stop in every variant.

| | N: Nav2 plans on each leader | H: N plus a central conflict check | C: central planner |
|---|---|---|---|
| Path planning | Each leader's Nav2 | Each leader's Nav2; the coordinator accepts or rejects the plan | One node, for all teams |
| Path following | Nav2 MPPI | Nav2 MPPI | Nav2 `controller_server` alone (`FollowPath`) |
| Two teams meeting | Handled late: costmaps, then goal cancel | Mostly avoided when goals are given; Nav2 may still replan into the other path | Planned around, as long as teams keep to their paths |
| Load per leader | Full stack | Full stack | No planner, BT navigator or behaviour server: about 180 MB and 0.2 core less (same sample), but the central planner adds its own load |
| New code to validate | Coordinator | Plus a path-crossing check in step 3 of section 3.5 | Plus planning, replanning, path hand-over and blockage handling |
| Central node dies | Teams hold on the lost heartbeat | Same | Same |

"Optimal" needs care: with an unknown map no solver can promise an optimal path, only a good plan on what is known now. A practical C plans one team after another (by priority), which is not jointly optimal.

Starting points for C, read in the code and not tried on a SLAM map:
- `assembly_planner.AssemblyPlanner` (Hybrid A*, car-like arcs) accepts any `GridMap`, so it can be given one built from the merged SLAM map (unknown = obstacle) without editing it. It would need `allow_reverse=False` and `min_radius` 0.8 to match Smac. Limits: it needs a straight 1 m approach into the goal, uses a weighted heuristic (1.6), gives up after 80,000 expansions, and its speed on a 40 x 28 m hall (about 450,000 cells at 5 cm) is unmeasured.
- `multi_robot_assembly.schedule` reserves space and time by priority. It assumes robots park for good and follow a common clock. For exploration a simpler rule fits better: a team's path stays reserved until its tail has passed.

**Safety coupling of C.** The fleet monitor tracks and cancels `NavigateToPose` goals only, and the leader-state publisher reads that action's status. A `FollowPath` goal sent directly is invisible to both; after a stop only Nav2's progress checker (5 s) would end it. The central node would have to cancel on every state other than `RUN`, or the fleet monitor would change. C also replaces the planner, a protected component.

**Recommendation: build H; keep C as a later switch.** H gives most of the coordination with no new planner and no further protected changes. Move to C only if P2 shows that team conflicts or Nav2 load justify it. Results under N/H and C would not be comparable, so pick one before the scored runs.

Later work, deferred by the owner and not designed here: an offline known-map solver as an upper bound.

## 4. Files

New:

| File | Purpose |
|---|---|
| `langrobot_bringup/launch/mapping_sim.launch.py` | Teams, per-robot LiDAR and bridge, SLAM, AMCL, Nav2, monitors, remaps, generated parameter files |
| `langrobot_bringup/config/mapping.yaml`, `rviz/mapping.rviz` | Team split, merge, frontier and release settings |
| `langrobot_formation/.../mapping_coordinator.py`, `mapping_logic.py` | Coordinator; pure team split, assignment and merge functions |
| `.../map_merge.py`, `team_obstacles.py`, `localisation_bridge.py` | Sections 3.4, 3.6, 3.2 |
| `langrobot_formation/test/test_mapping.py` | Unit tests for the pure functions |

Existing files that change:

| File | Change |
|---|---|
| `langrobot_formation/setup.py` | New entry points |
| `langrobot_bringup/launch/leader_nav.launch.py` (**protected**, Nav2) | Arguments for namespace and node list; defaults keep today's behaviour |
| `langrobot_bringup/package.xml` | `exec_depend` on `nav2_amcl` |

The rack worlds move from `mapping_dev/worlds/` into the package as a separate step.

### Protected components (approved for mapping mode only, D10)

| Component | Code or file edit | Behaviour change in mapping mode |
|---|---|---|
| Nav2 configs | `leader_nav.launch.py` edited; YAML and BT unchanged | A derived copy of `leader_nav2_params.yaml` per leader: frames and topics renamed, global static layer on `/langrobot/merged_map`, `allow_unknown: false` and wider inflation (as swarm exploration does today), teammate topic per leader |
| Nav2 planner and controller (Smac, MPPI) | None | Same settings; run k times |
| Ackermann controllers | None | None |
| Follower controller | None | `map_to_odom` comes from AMCL instead of simulated positioning; per-team topics |
| Safety supervisor | None | Follower LiDAR required; `brake_decel` on all leaders; per-team topics |
| Fleet monitor | None | k instances, per-team holds |
| Leader-state publisher | None | k instances, per-team topics |

`assembly_planner.py` is not used in N or H; option C would reuse it unchanged, on the SLAM map.

## 5. Risks, and a pilot before building everything

| Risk | Check |
|---|---|
| AMCL on a growing map loses a follower | Pilot P1: one team of 4, a few aisles |
| A SLAM loop closure shifts the map. The follower controller rejects a correction jump over 0.3 m, and keeps rejecting it, so the column stops. The leader's recorded trajectory also gains a false segment (`leader_state_publisher.py`) | P1 with a full loop of the hall |
| Team maps drift apart; a wall from team A lands on team B's robot in the merged map and planning fails | P2: k = 2; measure wall precision, and count meetings between teams |
| Too slow at k = 7 | P3: n = k = 7 for a few minutes; record real-time factor, RAM, missed loops. **Freeze run length and the experiment matrix only after P3** |
| Long identical aisles cause wrong loop closures | Measured by the map metrics; a result, not only a fault |

Build order: team split and bridge for k = 1, then merge and coordinator for k = 2, then k = n. Run the existing regression after the `leader_nav.launch.py` change.

## 6. Decisions for the owner

| # | Decision | Recommendation |
|---|---|---|
| D1 | Follower localisation: AMCL on the team map, or own SLAM | **AMCL.** Revisit if P1 fails. Follower maps offline if wanted |
| D2 | Do followers' scans count towards the mapped result? This defines what "n robots" contributes | **No in version 1:** the live map is built by leaders. State this; analyse follower scans offline |
| D3 | Map merging | **Own merge node (option A)** |
| D4 | Knowledge of relative start poses | **Exact** in version 1; pose noise as a later sensitivity test |
| D5 | Fault in one team | **Hold that team only**, global E-stop |
| D6 | Nav2 on each leader | **Today's stack without smoother and waypoint follower**, identical for all k |
| D7 | Column backup when a team is stuck | **None in version 1.** Count stuck teams; revisit after P2 |
| D8 | Speed limit (see section 7) | **Keep Nav2's existing 0.35 m/s** |
| D9 | Run length and matrix (10 pairs, 5 seeds, 3 layouts) | **Decide after P3** |
| D10 | Approve the protected-component changes in section 4 | **Approve for mapping mode only** |
| D11 | Who plans the paths: each leader (N), leaders with a central check (H), or a central solver (C), section 3.9 | **H first**; decide on C after P2 |

## 7. Found while checking

1. **Teammate costmap marking is limited to the area near the map origin.** `teammate_scan_filter` publishes `/leader/teammates_cloud` in frame `map` and the Nav2 source has no `sensor_frame` set, so Nav2 measures their marking range from the map origin, not from the robot (`observation_buffer.cpp`, `obstacle_layer.cpp`). Globally, teammates more than 8 m from the leader's start are not marked. In the 4 x 4 m local costmap, the cloud is ignored once the origin leaves the window. Read from source, **not reproduced in a run**. It affects today's modes. **Since then** a separate session has set `sensor_frame: leader/base_footprint` on both `teammates` sources in `leader_nav2_params.yaml` (live tree, uncommitted); its test results are not reviewed here. Runs before and after that edit are not the same configuration.
2. **The rack-factory spec's "0.18 m/s swarm speed limit" does not limit exploration.** 0.18 is the column-backup `max_speed`. The leader's Nav2 limit is 0.35 m/s.
