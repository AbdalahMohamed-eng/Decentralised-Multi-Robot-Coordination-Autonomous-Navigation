# One silent slam_toolbox node, how to guard against it, and the architecture for simulation and real robots

Written 2026-12-25 from recorded logs, installed files and opened web pages. No Gazebo or ROS program was started for this.
Web statements are paraphrased, with the place to check them. **[H]** marks a hypothesis, **[L]** a fact read in a local file.

Short names of local files:

| Short name | Path |
|---|---|
| V2 | `../../../../../validation_logs/20261225/sector_division/n7_ware_v2` (failed run) |
| V1 | `../../../../../validation_logs/20261225/sector_division/n7_ware_v1` (good run) |
| PKG | `../../../../src/langrobot_mapscale` |

## 1. Why did one slam_toolbox node stay silent?

### Takeaway
robot4's node ran and ended normally, but no scan ever reached its callback. The most likely cause [H] is an open Fast DDS 2.6 shared-memory
fault (issue 6569) that leaves a healthy process deaf for good without an error in the log. It is not proven for this run. The mission lost a
robot because the readiness check cannot see a robot without SLAM.

### Cited Findings

**What the logs show [L]**
- robot4's node logged stack size, solver and preconditioner (V2/launch.log:1009, 1017, 1018), then nothing until the stop signal (line 11322).
- The other six printed "Registering sensor" at lines 1083, 1102, 1104, 1106, 1108 and 1119, about 34 to 40 s after their first log line. V1 has seven such lines.
- The process ended by itself with exit code 0 ("process has finished cleanly", V2/launch.log:11636). No escalation to SIGTERM is logged.
- No `RTPS_TRANSPORT_SHM` line in V2/launch.log.
- robot4 never sent a map (`map_upload` robot4 = 0, others 1502, V2/run.json). `map_saver` failed twice for it (V2/meta.txt:8).
- The map merger received 2035 paired robot4 scans and had no transform for them (V2/merger.json, `no_tf`).
- **Correction to the task text:** SLAM of the camera robots does not listen to the topic the merger hears. It listens to `/robotK/scan_slam`
  (PKG/launch/mapscale.launch.py:601), published by `team_awareness.py` in the same callback right after `scan_filtered`. That robot4's
  `scan_slam` went out is therefore inferred from the code (no traceback of that node during the run), not recorded.
- At most 89 launched processes were alive at once, the same in V1 and V2 (counted from the start and end lines of launch.log).

**It happened before [L]** (count over all `validation_logs/2026122*/sector_division/*/launch.log`)
- 72 seven-robot runs started SLAM. In 66 at least one node registered. In 3 of these exactly one node of seven stayed silent:

| Run | Silent robot | Fast DDS settings |
|---|---|---|
| 20261220 `n7_depot_assembled08_secdiv_v0.45_rtf0.1_r3b` | robot1 | standard (health check 1 s) |
| 20261223 `n7_pictures_check2_nostart1` | robot1 | standard |
| 20261225 `n7_ware_v2` | robot4 | `dds_one_computer.xml` (health check 10 s) |

- That is 3 of 66 runs (4.5 %, 95 % interval 0.9 to 12.7 %) and 3 of 462 node starts (0.65 %). None of the three logs has a shared-memory error line.
- Six further runs had no registration at all. Five of them have 33 to 47 shared-memory error lines: the known participant-limit failure
  (docs/TEST_RESULTS.md 5bv), a different fault. The sixth (`n7_final`) is marked "team never started" and has no such lines; its cause was not examined.

**What the source code says**
- slam_toolbox 2.6.10 creates its scan subscriber before it loads the solver, so the subscriber existed when the last log line was written.
  — [slam_toolbox_common.cpp, humble, `configure()` and `setROSInterfaces()`](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp)
- It publishes map->odom only after a first scan was accepted. — same file, `publishTransformLoop()`
- Its scan filter reports a dropped scan at INFO level, at most every 2.5 s of the node's clock ([L] `/opt/ros/humble/include/tf2_ros/tf2_ros/message_filter.hpp:709-714`).
  With a clock that stays at 0 this message never appears ([L] `rcutils/logging_macros.h:183-195`).
- slam_toolbox in Humble is a plain node, not a lifecycle node ([L] `/opt/ros/humble/include/slam_toolbox/slam_toolbox_common.hpp:59`). In Jazzy it is one.
  — [humble header](https://github.com/SteveMacenski/slam_toolbox/blob/humble/include/slam_toolbox/slam_toolbox_common.hpp), [jazzy header](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/include/slam_toolbox/slam_toolbox_common.hpp)
- Its `main()` first creates a temporary node to read the stack size, destroys it, then creates the real one.
  — [slam_toolbox_async_node.cpp, humble](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_async_node.cpp)
- rmw_fastrtps creates the DDS participant with the first node of a context and destroys it with the last. So each SLAM process opens, closes and
  reopens its ports within about a second. — [rmw_node.cpp 6.2.11](https://github.com/ros2/rmw_fastrtps/blob/6.2.11/rmw_fastrtps_cpp/src/rmw_node.cpp),
  [init_rmw_context_impl.cpp 6.2.11](https://github.com/ros2/rmw_fastrtps/blob/6.2.11/rmw_fastrtps_shared_cpp/src/init_rmw_context_impl.cpp)
- The second participant gets a new identity, so peers cannot mistake it for the first. — [RTPSDomain.cpp 2.6.12, `get_id_for_prefix()`](https://github.com/eProsima/Fast-DDS/blob/v2.6.12/src/cpp/rtps/RTPSDomain.cpp)

**Known faults that match**
- **Fast-DDS 6569 (open, 2026-10-11):** the named lock of a shared-memory port is itself deleted when a port closes. Two processes can then work on one
  port at the same time, and the listener can stay on a deleted segment that still says "ok". It is deaf for good; only its restart helps. Reported for
  2.6.10 and 2.6.12 on Humble. The reporter's test: a deaf subscriber in 2 of 3 rounds, 0 of 3 without the deletion. They state the exact interleaving was
  not captured in a debugger. — [issue 6569](https://github.com/eProsima/Fast-DDS/issues/6569)
- The deletion is in the installed version. — [SharedMemGlobal.hpp 2.6.12, `~Port()`](https://github.com/eProsima/Fast-DDS/blob/v2.6.12/src/cpp/rtps/transport/shared_mem/SharedMemGlobal.hpp)
- Its symptoms are logged as warnings, and Fast DDS shows only errors by default, so an empty log does not speak against it.
  — [Log.cpp 2.6.12](https://github.com/eProsima/Fast-DDS/blob/v2.6.12/src/cpp/fastdds/log/Log.cpp)
- **Fast-DDS 6658 (open, 2026-11-29):** after a stall longer than the participant lease, single endpoint pairs may never match again until a restart. Mostly
  services, sometimes a topic. Analysed on 3.6. — [issue 6658](https://github.com/eProsima/Fast-DDS/issues/6658)
- The lease in 2.6.12 is 20 s, announced every 3 s. — [RTPSParticipantAttributes.h](https://github.com/eProsima/Fast-DDS/blob/v2.6.12/include/fastdds/rtps/attributes/RTPSParticipantAttributes.h)
- **Fast-DDS 6502 (open, 2026-08-10):** a deadlock between a timer and participant removal. — [issue 6502](https://github.com/eProsima/Fast-DDS/issues/6502)
- ROS documentation: one participant per process, two ports each; above 120 processes on a computer the ports run into the next domain.
  — [About-Domain-ID, humble source](https://github.com/ros2/ros2_documentation/blob/humble/source/Concepts/Intermediate/About-Domain-ID.rst)
- Fast DDS tries at most 100 further ports for a new participant (`mutation_tries`). — RTPSParticipantAttributes.h, as above

### Inferences

**Ranking**

| # | Cause | For | Against or missing | Confidence |
|---|---|---|---|---|
| 1 | Deaf shared-memory port after a race at start-up (6569) **[H]** | same versions; healthy process, no error line; needs many processes opening ports at once (42 more were launched in the same burst); SLAM opens its ports twice | not observed directly; the issue provokes it with stalled listeners, not with a start-up burst | medium |
| 2 | Scan writer and reader never matched (discovery, 6658 type) **[H]** | same symptom; the computer was overloaded: robot1's controller took 20 s between two start-up lines (V2/launch.log, 1798219453 to 1798219473) | needs a stall above 20 s on one side only; described for 3.6 | low to medium |
| 3 | Lost wake-up in rclcpp or rmw **[H]** | would be silent too | the next scan or clock message would wake the node; no matching report found | low |

**Excluded or very unlikely**

| Cause | Evidence |
|---|---|
| Crash or blocked main thread (6502) | clean exit on the first signal (V2/launch.log:11636) |
| Only the transforms missing | the filter would have written a line every 2.5 s; robot3 and robot6 show it is visible (lines 2784, 2787). Holds only if the node had the clock |
| Only the clock missing | scan and transform alone are enough to register the sensor |
| Participant limit | 89 processes; the logs of that failure contain error lines, this one does not |
| Wrong topic, QoS or parameter | one launch loop for all robots; robot4 worked in V1 |
| Lost service at start | the node waits for no service before it handles scans |

- Raising the health check from 1 s to 10 s did not remove this fault: V2 had the 10 s.
- **How to prove it next time (30 s, before any restart):** `grep fastrtps_port /proc/<pid>/maps`. A port marked `(deleted)` proves cause 1. If none is
  deleted, `ros2 topic info -v /robot4/scan_slam` shows whether the pair was matched (cause 2).

### Gaps
- Nobody looked at the process while it was deaf, so cause 1 and 2 cannot be separated for V2.
- No slam_toolbox issue with this symptom was found; the GitHub search was short (rate limit). The nearest, [645](https://github.com/SteveMacenski/slam_toolbox/issues/645), is a namespace question on Galactic.
- Whether other node types also go deaf at about 0.65 % is unknown; only SLAM nodes print a line that can be counted.

## 2. Which guard detects and repairs it?

### Takeaway
Check results, not processes: a robot is ready when its own scan, map, map->odom and one real plan exist. Restart only the silent node, at most three
times, then start without the robot. During the mission a robot whose SLAM goes stale gets no goals.

### Cited Findings

**Why the present checks let robot4 through [L]**
- `explorer.ready()` asks for the **team** map, a pose and two action servers (PKG/scripts/explorer.py:225-227). None of these needs robot4's SLAM.
- The pose comes from `team_awareness.lookup()`, which falls back to start pose plus odometry (PKG/scripts/team_awareness.py:78-93). The fallback hides the failure.
- Nav2's planner was "ready" although its costmap had no transform (first message V2/launch.log:1502). All 22 goals of robot4 were REJECTED, "no Nav2 path" (V2/exploration_robot4.json).
- `health.py` never marked it: heartbeats kept coming (not `lost`), and the nine nudges moved it more than 0.3 m each, which resets the count (not `unfit`).
  V2/allocation.jsonl has no such event.
- `start_timeout_s` exists but is 0 = wait for all (mapscale.launch.py:909). It would not have helped: robot4 reported ready.

**Mechanisms in Humble**
- `respawn=True` restarts a process after **any** exit, also exit code 0 ([L] `/opt/ros/humble/lib/python3.10/site-packages/launch/actions/execute_local.py`, after `ProcessExited`).
  A silent process does not exit, so respawn alone does nothing; something must end the process first. The Humble version has no limit on the number of restarts.
- Nav2 combines `respawn` (delay 2 s, off by default) with bonds: the lifecycle manager waits 4 s for a bond, then up to 10 s for the server to return, and starts the
  stack again. — [navigation_launch.py](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/launch/navigation_launch.py),
  [lifecycle_manager.cpp](https://github.com/ros-navigation/navigation2/blob/humble/nav2_lifecycle_manager/src/lifecycle_manager.cpp)
- Lifecycle nodes let a system make sure every needed node is up before work starts, and replace nodes while running.
  — [nav2_lifecycle_manager README](https://github.com/ros-navigation/navigation2/blob/humble/nav2_lifecycle_manager/README.md)
- The Discovery Server replaces peer-to-peer discovery: fewer messages, no multicast. — [ROS 2 tutorial, humble source](https://github.com/ros2/ros2_documentation/blob/humble/source/Tutorials/Advanced/Discovery-Server/Discovery-Server.rst)
- A participant is heavy (threads, discovery, CPU); since Foxy all nodes of one context share one. — [Node to participant mapping](https://design.ros2.org/articles/Node_to_Participant_mapping.html)

### Inferences

**Guard, step by step** (times are proposals, derived from V1 and V2, not tested)

1. **`robot_ready`, one small node per robot**, logic in a pure module with unit tests. Ready = all four true for 2 s:

| Check | How | Value |
|---|---|---|
| scan arrives | subscribe to SLAM's own input topic | 3 messages in 2 s sim |
| SLAM works | TF `robotK/map` -> `robotK/odom` directly, **no fallback** | younger than 1 s sim |
| map exists | `/robotK/map`, transient local | received, size above 0 |
| planner plans | one `ComputePathToPose` to a free point 0.5 m away | SUCCEEDED |

2. **Repair.** Scan arrives but no map->odom for 30 s wall: save the proof (`/proc/<pid>/maps`, `ros2 topic info -v`), send SIGINT to this SLAM process, let
   `respawn=True, respawn_delay=2.0` start it again. The process is found by `__ns:=/robotK`, as `eval/inject_failure.py` already does. Three tries.
3. **Start gate.** The coordinator counts only robots that pass step 1. Set `start_timeout_s` above 0, so a hopeless robot is left out and named in `run.json`.
4. **During the mission.** map->odom older than 5 s sim: state `no_position`, no goals, claims released, robot stays an obstacle. A third state in `health.py`.
5. **Second net in `health.py`:** five planner rejections in a row mean unfit, whether or not the robot moved in between. This would have caught robot4 after its fifth goal. Check offline on recorded runs that it does not stop healthy robots.
6. **Remove the fallback pose from the status**, or publish its source (`slam` or `odometry`) so that every reader can tell.

**Restart during a mission**
- Camera robots: position-safe by configuration. Scan matching and loop closing are off (PKG/config/slam_depth.yaml), so map->odom starts and stays at identity.
  The robot's own map starts empty again; the merger must keep the old one. To be tested.
- LiDAR robots: not safe. The correction is lost and the map jumps. Take the robot out instead.
- If failures are independent, a second silent start after a restart has a chance of about 0.65 %.

**Prevention, cheapest first** (each needs the offline test below)

| Option | Effect on cause 1 | Cost |
|---|---|---|
| Start SLAM in groups of two, each after the previous has registered | smaller burst | a few seconds |
| SLAM processes with a UDP-only profile (`additional_env` in the launch file) | no shared-memory port, so no such fault | scans are small; pictures keep shared memory |
| Own 10-line `main()` without the temporary node | ports opened once | small C++ file; the class is installed in `libasync_slam_toolbox.so` |
| One process per robot for its Python nodes | about 35 participants fewer | larger change; one crash stops all of them |
| Fast DDS 2.6.12 with the one-line change of issue 6569 | removes the cause as reported | self-built library, not accepted upstream |
| Discovery Server | helps cause 2 and Wi-Fi, **not** cause 1 | an extra process, single point of failure |

- CycloneDDS is no way out here: seven-robot runs broke with it (project memory, 2026-12).
- **Offline test without Gazebo:** extend `~/ackermann_ws/tools_local/dds_start_test/shm_test.py` with a node kind that creates, destroys and recreates its
  context. 90 processes, 50 starts per option, count the deaf ones. At 0.65 % per start about 460 starts are needed to see three.

### Gaps
- Bonds are no complete answer: slam_toolbox 2.6 has none, and a bond shows that a process lives, not that scans arrive.
- None of these options was run.

## 3. How do Nav2, Open-RMF and field teams handle readiness, health and a failed robot?

### Takeaway
All separate "process alive" from "fit for work" and take a robot out of the assignment explicitly. Published SubT papers describe health monitoring and
timeouts, but give little detail on automatic restarts.

### Cited Findings
- **Nav2:** ordered start of all servers, bonds, stop and restart of the whole stack when one server is lost. — sources in section 2
- **Open-RMF:** a decommissioned robot takes no new tasks but still carries out its queue. — [RobotUpdateHandle.hpp, humble](https://github.com/open-rmf/rmf_ros2/blob/humble/rmf_fleet_adapter/include/rmf_fleet_adapter/agv/RobotUpdateHandle.hpp)
- Usual order after a breakdown: decommission, give the queued tasks to others, cancel the running task, repair, recommission. A task already started cannot be
  handed over automatically. — [Open-RMF discussion 634](https://discourse.openrobotics.org/t/handling-robot-breakdowns-in-open-rmf-634/44582)
- A status such as "offline" is shown to people only; it did not change the assignment (2022). — [discussion 216](https://discourse.openrobotics.org/t/robot-update-handle-override-status-216/44879)
- **CoSTAR (NeBula):** robots watch the health, battery and working level of the team as input to task allocation; a base-station assistant includes a system health
  monitor. — [arXiv 2103.11470](https://arxiv.org/abs/2103.11470), sections 3 and 11
- **CSIRO Data61:** decentralised auction (consensus-based bundles). A navigation goal without progress before a timeout fails, the way is suppressed or made
  expensive, and other tasks are chosen. — [arXiv 2302.13230](https://arxiv.org/abs/2302.13230), section 4
- **MARBLE:** with no messages a robot acts as if there were no coordination. The operator can reset one robot's map on all others. A robot's own map wins over
  merged data, because small alignment errors had blocked free ways. — [arXiv 2110.04390](https://arxiv.org/abs/2110.04390), sections 3, 8, 9
- **CERBERUS:** a motion estimate is passed on only if it passes a health check. — [arXiv 2201.07067](https://arxiv.org/abs/2201.07067), section 6.2
- **Newer work:** fault detection from task progress, health as cost and as a mask in the allocator, and a penalty against constant reassignment.
  — [arXiv 2603.14622](https://arxiv.org/abs/2603.14622) (abstract read only)

### Inferences
- `lost` and `unfit` in `health.py` already follow this pattern. Missing is "alive, but without a position".
- Progress is the most general signal. robot4 had 22 goals and no success; any progress rule finds that.

### Gaps
- No SubT paper opened here describes the automatic restart of a single node in enough detail to copy.
- The papers were searched by keyword, not read from beginning to end.

## 4. Architecture for simulation and real robots

### Takeaway
Keep the ROS-free core and thin nodes. Make the edges (sensors, wheels, clock, start pose, message settings) replaceable adapters chosen by configuration.
Split the allocator in small steps behind recorded behaviour, not by a rewrite.

### Cited Findings
- **Ports and adapters:** the application runs and is tested without its real devices; an adapter per technology translates at each port.
  — [Cockburn, 2005](https://alistair.cockburn.us/hexagonal-architecture/)
- NeBula isolates hardware-specific modules for the same reason. — [arXiv 2103.11470](https://arxiv.org/abs/2103.11470), section 4
- **ros2_control:** hardware components are the abstraction of the physical hardware; controllers do not know which one runs.
  — [getting_started, humble source](https://github.com/ros-controls/control.ros.org/blob/humble/doc/getting_started/getting_started.rst)
- **REP 105:** `odom` is smooth and drifts; `map` does not drift but may jump and is a poor frame for local control. With several maps, `earth` links them.
  — [REP 105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)
- **REP 103:** SI units, radians, x forward, y left, z up. — [REP 103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)
- **Behaviour trees** are presented as modular and reactive, and as a generalisation of earlier switching structures. — [Colledanchise and Ogren, arXiv 1709.00084](https://arxiv.org/abs/1709.00084) (abstract read only)
- **Strangler fig:** replace a grown system piece by piece along seams; the temporary connecting code is worth its cost. — [Fowler](https://martinfowler.com/bliki/StranglerFigApplication.html)
- **Characterisation tests** record what the code does now, not what it should do. — [Feathers](https://michaelfeathers.silvrback.com/characterization-testing)

**Size of the present code [L]** (counted with Python's `ast`, 2026-12-25)

| File | Lines | Longest function | `if` | Note |
|---|---|---|---|---|
| PKG/scripts/allocator.py | 1532 | `step` 199 | 183 | one class, 58 methods, 180 different `self` names, about 43 parameters |
| PKG/langrobot_mapscale/sector_division.py | 1420 | `update` 128 | 157 | ROS-free |
| PKG/langrobot_mapscale/alloc.py | 1008 | `rank` 112 | 87 | ROS-free |
| PKG/scripts/explorer.py | 761 | `__init__` 86 | 106 | one class, 41 methods |

### Inferences

**Signs that the allocator must be split.** Most apply:
- logic in the node although the rule says thin nodes; one class for all strategies (coop, bands, sectors, division, picture round);
- `if self.strategy == ...` inside shared functions such as `on_result`;
- a fix for one strategy changes another; `on_result` handles goals, nudges, make-way moves and pictures in one place (106 lines);
- a test needs the whole node instead of one function.

**Target**

| Part | One responsibility | ROS |
|---|---|---|
| `TeamState` | poses, claims, health, map: the only place with state | no |
| `Strategy` (one class each) | state in, wanted goals out | no |
| `GoalLedger` | goal sent, accepted, ended, black-listed | no |
| `RobotPhase` | table of states and allowed changes per robot | no |
| `allocator_node` | topics, parameters, timer | yes |

- For fewer than about ten robot states a written state table is enough and easy to test. A behaviour tree pays off for the robot's own driving behaviour, where Nav2 brings one.

**Lowest-risk order**
1. Record: feed the inputs of 3 to 5 recorded runs (V1, V2 and one per strategy) to the present code offline and save every order as the reference.
2. Move code without changing it, one part per commit, `GoalLedger` first (clear edges). The reference must stay identical.
3. Put new behaviour only into the new parts. Delete the old branch when its strategy has moved.
4. One Gazebo run at the end of the split, not after each step.
- Do not mix the split with a change of behaviour, and do not start it shortly before the one permitted run.

### Gaps
- No source gives a line count at which a node must be split; the signs above are engineering judgement.
- Whether the recorded runs contain every input the allocator needs for a replay was not checked.

## 5. Which simulation shortcuts break on real robots?

### Takeaway
The five below are the usual ones. Start poses and clocks come first, because the merged map depends on both.

### Cited Findings

| Shortcut | What happened or is documented | Usual cure |
|---|---|---|
| Exact start poses | MARBLE: a gate-detection error made one robot's map block another's corridor ([arXiv 2110.04390](https://arxiv.org/abs/2110.04390), 9) | CERBERUS: AprilTags with known coordinates at the start, as a prior in the map ([arXiv 2201.07067](https://arxiv.org/abs/2201.07067), 6.3) |
| One perfect clock | CERBERUS calls synchronisation a key factor between several robots (section 8) | chrony, base station as the server (same place) |
| Discovery by multicast | Fast DDS: multicast is less reliable over Wi-Fi ([documentation 2.6](https://github.com/eProsima/Fast-DDS-docs/blob/v2.6.10/docs/fastdds/use_cases/wifi/wifi.rst)); MARBLE's mesh avoided it | list of known peers or Discovery Server (same page) |
| Ideal pictures | RealSense guide: poor exposure is the main reason for bad depth ([tuning guide](https://dev.realsenseai.com/docs/tuning-depth-cameras-for-best-performance)) | check auto-exposure, set exposure before gain |
| Wheels that never slip | CERBERUS: wheels slipped in mud, more at speed (10.4.1) | robot_localization: use only velocities from the wheels, heading rate from the IMU ([guide](https://github.com/cra-ros-pkg/robot_localization/blob/humble-devel/doc/configuring_robot_localization.rst)) |

- CSIRO: communication was not modelled well in simulation, which caused great difficulty when the fleet grew. — [arXiv 2302.13230](https://arxiv.org/abs/2302.13230), section 8.1
- CoSTAR: simulation sped up the work, but validation on hardware stays necessary. — [arXiv 2103.11470](https://arxiv.org/abs/2103.11470), section 14.8

### Inferences
- Already in place [L]: wheel speed plus gyro, errors of a real camera in the scan (`camera_noise.py`), start-pose jitter, one launch per computer (`eval/launch_split.sh`).
- Still a shortcut [L]: the spawn pose is given to every node as exact; `dds_one_computer.xml` allows only this computer (127.0.0.1), so real robots need a second profile.
- The guard of section 2 is the same on real robots if its limits are parameters and wall time is used for "process is silent".

### Gaps
- The start-pose error the merger tolerates was not measured here. MARBLE used a limit, but its number was lost in the text extraction.
