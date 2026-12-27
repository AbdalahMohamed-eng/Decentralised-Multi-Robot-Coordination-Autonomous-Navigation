# Sector division: the team divides a hall

Seven robots start in a formation. The leader measures the hall and cuts it into areas. Each robot maps its own area, then helps where work is left.
The result is one map. Strategy name in the code: `sector_division`.

## A mission, step by step

```mermaid
sequenceDiagram
  participant C as coordinator
  participant L as division leader
  participant A as allocator
  participant R as robots
  C->>R: start (all robots ready)
  R->>R: robots 6 and 7 back out, the column follows the leader
  R->>L: free distances ahead, behind, left, right
  L->>A: division: areas and owners (first a guess, then measured)
  loop until every area is finished
    A->>R: one goal inside the robot's own area
    R->>A: reached / refused / aborted
  end
  A->>R: finished robots help in other areas
  A->>C: nothing left to explore
  C->>R: stop
```

1. **Start.** The leader drives ahead, the followers go after it, the last two reverse, so nobody is boxed in.
2. **Measuring.** Each robot reads from its LiDAR how far the space is free. The leader takes the front wall, the rear robots the back wall, all of
   them the side walls. A wall farther than the LiDAR sees (12 m) is not guessed: that side stays open.
3. **Dividing.** Seven robots form four groups from back to front: 6-7, 4-5, 2-3 and the leader. The hall is cut into four bands, and each band
   into a left and a right half: eight areas for seven robots. The eighth is free for the first robot that finishes. See
   [direction choice](direction-choice.md) for the other way to cut.
4. **Exploring.** A *frontier* is the edge between known floor and unknown space. The allocator gives each robot the best frontier of its area:
   short way, much new floor, no teammate near. The robot stands **inside its own area** to look at it.
5. **Finished area.** An area is done when no frontier is left in it. A spot that nobody could reach after two tries is given up and listed.
6. **Helping.** A robot with nothing left goes to the unfinished area with the most unknown floor, at most two helpers per area.
7. **End.** When nothing is left, the coordinator stops the team and the map is saved.

## Who does what

| Node | Task |
|---|---|
| `division_leader` | measures, cuts, publishes `/team/division` |
| `frontier_allocator` | finds frontiers, gives goals, notices failed robots |
| `mapping_explorer` (each robot) | carries out one goal: asks for a path, checks it, drives |
| `route_reservation` | two robots may not be at the same place within 8 s |
| `separation_guard` (each robot) | brakes when a teammate comes closer than planned |
| `map_merger` | [one map](map-merging.md) |
| `team_coordinator` | common start and end |

The robots drive themselves, but goals, reservations and the map come from **one** computer. This part is central, not decentralised.

## Sensors

`--sensor lidar` (default): 360 degrees, 12 m. `--sensor rgbd`: a depth camera, 87 degrees, 6 m. A camera robot cannot match scans reliably, so it drives
on wheels and gyro and corrects its heading with long straight walls ([ADR 0002](../adr/0002-camera-robots-odometry-and-no-hall-division.md),
[ADR 0004](../adr/0004-odometry-of-camera-robots.md)), and the team does not divide the hall but shares
frontiers. The ultrasonic safety sensors stay on in both cases.

## Use

```bash
./langrobot explore --robots 7 --formation column --world warehouse --watch
```

Important settings of the launch file (all are in `launch/mapscale.launch.py` with a description):

| Setting | Default | Meaning |
|---|---|---|
| `div_direction` | vertical | vertical, horizontal or auto |
| `div_help_mode` | share | `share`: every finished robot may help; `leader`: only the leader gets a helper |
| `div_max_helpers` | 2 | helpers per area |
| `nav_speed` | 0.45 in runs | m/s, at most 0.5 |
| `stop_rule` | completion in runs | stop when nothing is left |

## Problems and what the team does

| Problem | Reaction |
|---|---|
| a robot is silent for 8 s | its goal and route are released, another robot takes its area, it stays an obstacle on the map |
| 5 goals in a row fail without moving | it rests for 120 s, then tries again |
| the leader fails before dividing | a division made from the robots' positions becomes final, after 8 s when the robot is silent, after 30 s (`div_first_timeout_s`) when only its program is; until then the mission does not end. Robots with a camera share the whole hall instead |
| the leader fails while it measures | its last division becomes final |
| two robots block each other | the one with the higher number makes way; when all regions are done and everybody helps everywhere, it steps aside where it stands |
| a wall or rack ahead during the first straight drive | the robot stops with 1.2 m free in front of it (`div_turn_room_m`), so that a car can turn away; behind a teammate it stops later, because that one drives on |
| no path to a goal | another spot; after two failed looks the frontier is given up and listed |
| a robot hears nothing from the station for 10 s | it stops |
| the station computer fails | every robot stops, the mission is over (known weakness) |

## Results

GAZEBO-EXECUTED, 7 robots with LiDAR. Runs are functional checks: single runs, software changed between them, so the times are not a statistic.
None has been checked in RViz by the owner yet.

| Run | World | Time | Mapped | Checks |
|---|---|---|---|---|
| r12, r13, r14, r16 | warehouse | 284, 225, 227, 294 s | 98.98 to 99.7 % | 9 of 9 each |
| r18 | warehouse | stopped at the 300 s limit | 99.28 % | 7 of 9 |
| r19 (newest version) | warehouse | 194 s | 99.44 % | 9 of 9 |
| n7_real_all1 | factory | 660 s | 99.99 % | 9 of 9 after a rule change |
| n7_fail_f2, robot 4 switched off at 60 s | warehouse | 241 s | 99.11 % | 9 of 9 without that robot |

One run (r11) had one collision; the cause was corrected and none of the later ones had any. Every run with its number: [TEST_RESULTS.md](../TEST_RESULTS.md).

## How it became what it is

| Step | What was wrong | What changed |
|---|---|---|
| angular sectors (20 Dec) | 63 % after 300 s: sectors did not fit a rectangular hall | areas along the hall's axes |
| bands with a moving column (20 Dec) | 91 % after 300 s: followers waited for the leader | everybody starts at once |
| first sector division (20 to 21 Dec) | robots boxed in, robots leaving their area, areas closed too early | rear robots reverse; goals only inside the area; "done" means no frontier left |
| reliability (22 Dec) | turning radius was half the real one, stairs unseen, dead robots not replaced | corrected; failure handling added |
| factory (22 Dec) | position jump in long aisles, slow decisions | stricter loop closure, decision time halved |
| sharing (22 Dec) | finished robots stood idle | every finished robot helps |
| direction (23 Dec) | long halls gave each robot a block with many passes | horizontal cut and a choice, one Gazebo run so far, not finished in time |
