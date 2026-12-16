# LangRobot demo — command card

Every new terminal first:
```bash
source ~/ackermann_ws/langrobot_demo_env.sh
```

| Step | Command |
|---|---|
| Start Gazebo + RViz, 7 robots (rooms world) | `~/ackermann_ws/src/ackermann_robot/langrobot_bringup/scripts/demo.sh rooms 1` (about 2 min until AWAITING_FORMATION) |
| Fleet health (IDs, states, E-stop) | `ros2 run langrobot_formation fleet_cli status` |
| List formations (which can move) | `ros2 run langrobot_formation mission_cli formations` |
| Preview the column (nothing moves) | `ros2 run langrobot_formation mission_cli assemble 0` |
| Start the previewed assembly | `ros2 run langrobot_formation mission_cli confirm` |
| Dry-run another formation | `ros2 run langrobot_formation formation_cli 4 --dry-run` |
| Navigation goal | RViz **2D Goal Pose**, or `ros2 topic pub --once /leader/goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 2.0, y: 0.0}, orientation: {w: 1.0}}}"` |
| Exploration | `ros2 run langrobot_formation exploration_cli start` / `pause` / `resume` / `stop` / `status` |
| E-stop | `ros2 run langrobot_formation fleet_cli estop` |
| Reset (robots stay stopped) | `ros2 run langrobot_formation fleet_cli reset <your name>` |
| Resume (code from `fleet_cli status`) | `ros2 run langrobot_formation fleet_cli resume <your name> <code>` |
| Mission phase | `ros2 topic echo /langrobot/mission_phase` |

Two teams (3) can be assembled only in the warehouse (`demo.sh warehouse 1`); it does not fit the rooms
rendezvous. After an E-stop, nothing moves until reset + resume **and** a new goal or command.
Exploration stops by itself when no reachable frontier remains (COMPLETED) and saves the map under
`~/langrobot_maps/`.
