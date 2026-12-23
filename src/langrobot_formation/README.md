# langrobot_formation

Formations, followers without LiDAR, the assembly planner and the safety nodes.

| Part | Files | Guide |
|---|---|---|
| leader and followers | `leader_state_publisher`, `follower_controller`, `teammate_scan_filter`, `sim_positioning` | [leader-followers](../../docs/features/leader-followers.md) |
| shapes | `formation_catalog`, `formation_feasibility`, `formation_manager`, `formation_cli` | [formations](../../docs/features/formations.md) |
| assembly from scattered places | `assembly_planner`, `multi_robot_assembly`, `planning/`, `swarm_mission`, `cli/assemble` | [assembly](../../docs/formation/README.md) |
| safety | `ultrasonic_safety` (node), `ultrasonic_logic` (pure), `fleet_monitor`, `fleet_cli` | [system design](../../docs/system-design.md#5-safety-chain) |
| prototype, not connected | `leader_election` | |

Nodes, topics and parameters: [reference](../../docs/reference/nodes.md). Settings: `src/langrobot_bringup/config`.
Test: `python3 -m pytest src/langrobot_formation/test` (379 tests, about 4 minutes, no Gazebo).
