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

## Rules and next experiment

`CLAUDE.md` holds the working rules for Claude Code sessions (nothing counts as done without a
Gazebo + RViz run). The next experiment, LiDAR mapping with 1 / 2 / 7 robots, is specified in
`docs/EXPERIMENT_MAPPING_1_2_7.md`; its ROS-free core is `src/langrobot_exploration`
(unit-tested only, **not run in Gazebo**).
