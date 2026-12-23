# Leader with LiDAR, followers without

One leader and **six** followers (seven robots together). Only the leader has a LiDAR and a navigation system. The followers have no LiDAR and no camera: each one
drives along the path the leader really drove, a fixed distance behind it.

## How it works

```mermaid
flowchart LR
  L[leader: LiDAR, SLAM, Nav2] -->|"/langrobot/leader_state 20 Hz<br/>/langrobot/leader_trajectory 10 Hz"| F[follower_controller x 6]
  P[positioning] -->|map to odom| F
  F -->|"/langrobot/follower_states"| F
  F --> U[ultrasonic safety] --> W[wheels]
  M[fleet_monitor] -->|safety state 10 Hz| U
```

1. The leader publishes its path with the **distance driven** at every point.
2. Follower *k* looks for the point *k* x 0.8 m behind the leader **along this path**, not in a straight line. So it does not cut corners.
3. It steers to a point slightly ahead (pure pursuit) and drives a little faster or slower to hold the distance.
4. It slows down below 0.65 m to the robot in front and stops below 0.5 m.

## Safety

| Layer | Stops the robot when |
|---|---|
| ultrasonic sensors (3 front, 5 rear) | something is closer than the stopping distance, or a sensor does not answer |
| follower controller | the leader was not heard for 0.5 s, or the robot is 0.5 m off the path |
| fleet monitor | emergency stop, a robot in trouble; without its signal every robot stops by itself |

This is ordinary software, not a certified safety system.

## Use

```bash
./langrobot follow
```

Then in RViz: **2D Goal Pose**, click and drag. The leader drives there and the others follow. Emergency stop from a second terminal:

```bash
source langrobot.bash && ros2 run langrobot_formation fleet_cli estop
```

Own settings: distance, gains and layout in `src/langrobot_bringup/config/formation.yaml`, robots in `robots.yaml`, sensors in `ultrasonic.yaml`.

## What the followers need

They must know where they are. In the simulation this comes from Gazebo with 2 cm noise (`sim_positioning`). On physical robots something has to replace
it (UWB radio, motion capture or a LiDAR on each). With wheel odometry alone the error grew to 0.25 m over 30 m and two robots touched.

## Results and limits

Ran in Gazebo: straight, left and right turns, stop, lost communication, obstacle ([TEST_RESULTS.md](../TEST_RESULTS.md), section 1).
**Not repeated after the move into this folder structure.** A follower does not see an obstacle that appears beside its path until the
ultrasonic sensors do. The leader never reverses, because the first follower stands behind it. If the leader fails, the column stops; choosing a new leader exists only as a tested
prototype (`leader_election.py`) and is not connected.

Full description with all control laws: [LEADER_FOLLOWER_ARCHITECTURE.md](../LEADER_FOLLOWER_ARCHITECTURE.md).
