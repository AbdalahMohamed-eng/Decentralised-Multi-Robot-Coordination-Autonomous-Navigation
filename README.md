# Decentralised-Multi-Robot-Coordination-Autonomous-Navigation
A ROS 2-based multi-agent robotic swarm system featuring seven Ackermann-steered robots, decentralised coordination, LiDAR-based autonomous navigation, cooperative task execution, and distributed decision-making.


## Seven-robot leader–follower simulation (work in progress — not yet run in Gazebo)

One leader (LiDAR, one SLAM Toolbox instance, Nav2) and six followers driving as a column.
New code: `src/langrobot_msgs`, `src/langrobot_formation`, `src/langrobot_bringup`.
The existing robot (`src/ackermann_robot`, third-party, unmodified submodule) is reused.

```bash
git clone --recurse-submodules <this repo>
# build, run and validation steps: docs/SIMULATION_GUIDE.md
ros2 launch langrobot_bringup formation_sim.launch.py
```

Docs: `docs/CODEBASE_AUDIT.md`, `docs/LEADER_FOLLOWER_ARCHITECTURE.md`, `docs/FORMATION_CONTROL.md`,
`docs/SIMULATION_GUIDE.md`, `docs/ROS_TOPICS.md`, `docs/TEST_RESULTS.md`.
**Status: see `docs/TEST_RESULTS.md` — only the control law has been tested (offline).**

## Rules, plans and experiments

`CLAUDE.md` holds the working rules (nothing counts as done without a Gazebo + RViz run).
Plans: `docs/CONSOLIDATION_PLAN.md`; experiments: `docs/EXPERIMENT_MAPPING_1_2_7.md`,
`docs/EXPERIMENT_CAMERA_MAPPING.md`, `docs/EXPERIMENT_FORMATION_ASSEMBLY.md`; decisions: `docs/adr/`.
All new work is **not run in Gazebo** until `docs/TEST_RESULTS.md` says otherwise.
