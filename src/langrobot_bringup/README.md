# langrobot_bringup

Launch files, settings and run scripts of the leader-follower simulation.

| File | Task |
|---|---|
| `launch/swarm_sim.launch.py` | seven robots, mission, safety (used by `./langrobot follow`) |
| `launch/assemble.launch.py` | assembly from scattered places |
| `launch/formation_sim.launch.py` | the plain column (first version) |
| `launch/leader_nav.launch.py` | Nav2 of the leader |
| `config/formation.yaml` | distance, layout and gains |
| `config/ultrasonic.yaml` | sensors and stopping distances |
| `config/swarm_*.yaml` | mission and planner settings per environment |
| `scripts/env.sh` | the one place that knows where ROS, Nav2 and the runs are |
| `scripts/validation/` | probes that measure a running simulation |

Guide: [leader and followers](../../docs/features/leader-followers.md), [simulation guide](../../docs/SIMULATION_GUIDE.md).
