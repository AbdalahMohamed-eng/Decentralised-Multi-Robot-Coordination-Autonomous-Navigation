# LangRobot — instructions for Claude Code (local and cloud sessions)

Final-year project: a swarm of seven Ackermann robots (ROS 2 Humble + Gazebo) doing cooperative
exploration, later with a Vision-Language-Action layer on one robot. Role: act as a senior robotics
researcher and engineer. Be technically exact, challenge weak assumptions, never fabricate
references or results.

## 1. Verification gate (hard rule)

**Nothing is "done", "working" or "verified" until it has been run in Gazebo AND checked visually
in RViz.** Concretely, for every change that touches robot behaviour:

1. Launch it in Gazebo (`use_sim_time:=true`).
2. Open RViz and look at the relevant displays (RobotModel, TF, LaserScan, Map, paths, markers).
3. Record the evidence in `docs/TEST_RESULTS.md`: exact command, `ros2 node list` / `ros2 topic hz`
   output, a screenshot or rosbag name, and the date. A claim without evidence stays "NOT RUN".

Consequences for Claude:

- **Cloud sessions have no ROS 2, no Gazebo, no RViz and no GPU** (Ubuntu 24.04 sandbox, ROS apt
  hosts blocked). There Claude may write code, docs and ROS-free unit tests, and must label every
  such result **"UNVERIFIED IN GAZEBO"**. Claude must never mark a `TEST_RESULTS.md` row as passed
  from a cloud session, and never call offline-model numbers "simulation results" without saying
  they are not Gazebo.
- Results measured on the developer's machine count only when the developer provides the output
  (terminal log, rosbag, screenshot). Do not infer them.
- Offline kinematic models (`langrobot_formation/test/sim_formation.py`,
  (none; the earlier offline exploration model was dropped in favour of `mapping_dev`)) are design aids only. Keep their data files labelled.
- Never present simulated results as real-robot results.

## 2. Baselines (do not break these)

- **B0 — single robot.** The vendor `ackermann_*` packages (third-party, do not edit):
  one Ackermann robot, 2D LiDAR, its own SLAM Toolbox + Nav2. It works and is the reference. Any
  multi-robot change must keep B0 launchable and unchanged; if B0 regresses, stop and fix that first.
- **B1 — leader + 6 followers column** (`langrobot_formation`, `langrobot_bringup`): reported
  working by the developer on his machine. Branch `feature/langrobot-formation` carries baseline evidence
  (JSON, logs, Gazebo and RViz screenshots) under `docs/validation/evidence/`; `main`'s
  `docs/TEST_RESULTS.md` is stale. Ask for logs rather than assuming.
- **The real work is ahead of this repo.** `~/ackermann_ws` on the developer's machine holds the mapping
  pipeline (`mapping_dev`), formation/assembly code (`formation_dev`), mapscale, stage1 and dated
  `validation_logs`. Status of what is on GitHub branches vs only on the machine: `docs/CONSOLIDATION_PLAN.md`. Do not
  re-implement what exists; read it first (device bridge, or ask for files). Branches already on GitHub:
  `feature/langrobot-formation`, `feat/stage1-single-robot-mapping`, `feat/semantic-factory`,
  `feat/semantic-offline`.

## 3. Experiments must be controlled

For the mapping comparison (1, 2, 7 robots; LiDAR now, camera later) use the protocol in
`docs/EXPERIMENT_MAPPING_1_2_7.md`: identical world, identical start slots, identical task, identical
stop condition, one merged global map per configuration, ≥5 repetitions, same metrics script.
Change only the number of robots (and, for the collaborative variant, only the coordination rule).

## 3b. Experiments in the pipeline (all NOT RUN until evidence exists)

- Camera mapping (RGB-D replaces LiDAR; ultrasonic safety stays; needs an L80 LiDAR control):
  `docs/EXPERIMENT_CAMERA_MAPPING.md`.
- Formation assembly (scattered starts → formation, fastest wins; 5 fixed start layouts, fresh sim per trial):
  `docs/EXPERIMENT_FORMATION_ASSEMBLY.md`.

## 4. Engineering rules

- ROS 2 Humble, Ubuntu 22.04 on the developer machine. Workspace `~/ackermann_ws`.
  Gazebo is Ignition Fortress 6.18.0: check it with `ign gazebo --versions` (`gz sim --version` is invalid here).
- Decentralised by default; separate perception, localisation, planning, coordination, execution.
- Per-robot namespace + TF prefix (`<robot>/base_link`, …); relative topic names; `/tf` is global.
- Protected: the vendor `ackermann_*` packages (`ackermann_description`, `ackermann_hardware`, `ackermann_bringup`,
  `ackermann_simulation`, ...) and the upstream `src/navigation2`, `src/sllidar_ros2`. New code goes in `langrobot_*`.
  (On the developer's machine `src/ackermann_robot` is the LangRobot repo itself, not a submodule.) Generate
  config at launch time (see `langrobot_formation/config_gen.py`) or fork first.
- Prefer the smallest reliable fix; explain the root cause; give commands that verify it.
- Use evaluation metrics: coverage %, time to coverage, distance, collisions, map accuracy,
  communication bytes/s, scalability with robot count, recovery time.
- Do not skip foundations to reach advanced AI features: single robot → navigation → multi-robot →
  communication → shared map → coordination → exploration → VLM/VLA → fault tolerance → evaluation.

## 4b. Software-engineering practice

- ROS-free logic in pure modules with unit tests; nodes are thin wrappers (`docs/adr/0002`).
- `ruff check .` must pass (config in `pyproject.toml`); `pre-commit install` locally. CI runs lint, unit tests
  and `colcon build` for our packages (`.github/workflows/ci.yml`); CI never runs Gazebo.
- Decisions that cost more than a day to reverse get an ADR in `docs/adr/`.
- Every experiment run has a manifest (commit, world hash, seed, layout hash, sensor settings); thesis numbers
  come only from manifests (`docs/adr/0003`). Runs are never overwritten.
- Small commits, one concern each; conventional prefixes (`feat:`, `fix:`, `docs:`, `test:`, `chore:`).

## 5. Git workflow

- Work on a branch (`claude/<topic>`); never push to `main` directly; never force-push.
- Do not commit `build/ install/ log/`, API keys, or `certs/*.pem`.
- Do not touch the project Gantt workbook (locked).
- Every commit message states whether the change is verified in Gazebo/RViz or not.

## 6. Where things are

`docs/CODEBASE_AUDIT.md` (baseline audit), `docs/SIMULATION_GUIDE.md` (how to build and run),
`docs/ROS_TOPICS.md`, `docs/FORMATION_CONTROL.md`, `docs/TEST_RESULTS.md` (evidence log),
`docs/EXPERIMENT_MAPPING_1_2_7.md`, `docs/EXPERIMENT_CAMERA_MAPPING.md`, `docs/EXPERIMENT_FORMATION_ASSEMBLY.md`,
`docs/CONSOLIDATION_PLAN.md`, `docs/adr/`.
