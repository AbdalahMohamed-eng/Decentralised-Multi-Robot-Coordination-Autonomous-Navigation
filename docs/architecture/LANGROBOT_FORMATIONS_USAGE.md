# Numeric formation commands — usage and status (isolated copy, not merged)

| Command | Formation | Dry run (validate) | Moves today |
|---|---|---|---|
| 0 | single column (`--spacing` 0.7–1.2) | yes | yes, forward only |
| 1 | grid (`--rows --cols --lateral-spacing --longitudinal-spacing`) | yes | **no** (side lanes: increment 3/5) |
| 2 | circle (`--radius`, `--center-robot`) | yes | **no** |
| 3 | two teams (`--team-distance`, `--team-axis longitudinal|lateral`) | yes | longitudinal only |
| 4 | three abreast 3-3-1 | yes | **no** |

```bash
ros2 run langrobot_formation formation_cli 3 --dry-run
ros2 run langrobot_formation formation_cli 3
ros2 run langrobot_formation formation_cli 0
ros2 run langrobot_formation formation_cli status
```
Interface: service `/langrobot/set_formation` (`langrobot_msgs/srv/SetFormation`), latched
`/langrobot/formation_status` and `/langrobot/formation_assignment`.

An accepted command authorises one transition. When distances grow, the manager sends the leader one
straight goal and refuses if that straight stretch is not known free in the SLAM map. It publishes no
velocities. A swarm stop freezes the offsets; after the operator's resume the transition is marked failed
and must be commanded again (stricter than the proposal's "re-validate": nothing moves without a command).

Status: offline unit tests pass; **no Gazebo run yet** (`probe_multiform.py`: form_basic, form_estop,
form_comm, form_blocked are waiting for the safety regression to free the simulator).
