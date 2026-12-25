# Plan seven robots together, stop less

The best choice is a **rolling joint plan**: one list of every place that still has to be seen or photographed, shared out again and again over all seven robots as short ordered tours that end at about the same time, while each robot prepares its next goal before it has reached the present one. Build it second. First repair the defects that let a robot without a map run through a whole mission, let a cancelled drive go on, and let a robot reverse past a post at 0.04 m. In the four newest seven-robot runs the team spent only **34 to 42 % of its time driving to a goal**; a stop of about **6.5 s at every goal** costs up to 90 to 122 s of mission time, and joint tours over the same goals would be **23 to 33 % shorter**. Zero overlap is the wrong target: the plans with the least double driving make the slowest robot's way about twice as long, so aim for about 10 %. The photo rule is already close to its minimum in the two newest runs (13 to 14 % could go), so further thinning belongs after the mission, not in the driving. All numbers from this project are offline analysis of single Gazebo recordings, the savings are upper limits, and **none of the proposed changes has been run**, in Gazebo or on a real robot.

## Stops and lonely decisions cost more than bad routes

Four Gazebo runs of 2026-12-25 were taken apart second by second: `n7_fast3` (factory, 565 s) and `n7_ware2`, `n7_ware_v1`, `n7_ware_v2` (warehouse, 393, 416 and 402 s). In `n7_ware_v2` robot4 had no map, so six robots did the work. Each saving below is what would fall away in hindsight if that loss alone were gone. The savings do not add up, and waiting for each other's map is not modelled ([savings](../../../../validation_logs/20261225/loss_study/q9_savings.out), [tours](../../../../validation_logs/20261225/loss_study/q4b_a.out)).

| Loss | Most it could save: fast3 / ware2 / ware_v1 / ware_v2 |
|---|---|
| Standing about 6.5 s between two goals, if it were 1 s | **122 / 96 / 99 / 90 s** |
| Goals given one at a time instead of as joint tours (60 s windows) | **129 / 97 / 80 / 106 m** of way |
| Photo trips that bring at most 5 new pieces | 112 / 84 / 16 / 8 s |
| Some robots finished while others still work | 74 / 61 / 20 / 38 s |
| Idle, no goal offered | 42 / 28 / 24 / 59 s |
| Driving backward at 0.25 m/s | 41 / 12 / 10 / 7 s |
| Routes refused because of a teammate | 24 / 4 / 6 / 12 s |

**The stop is the largest loss that needs no better plan.** It consists of 3.0 s of settling, about 2 s until the next goal arrives, 1.0 s of planning and 0.5 s of route reservation ([code audit](notes/code_audit.md)). About 2 s of it are pure polling: answers are read in 0.5 s ticks instead of when they arrive. If the robot also asks for its next goal, plans it and reserves the route while it still drives, about two thirds of the possible saving remains even with the 3 s kept.

The 3 s themselves need a measurement before anybody shortens them. For camera robots scan matching is switched off ([slam_depth.yaml](../../../src/langrobot_mapscale/config/slam_depth.yaml)), so there is no match to wait for. But the stop has a second user: the gyro's constant error is learned only while the wheels stand still, after the first 0.5 s and with a 5 s average ([gyrobias.py](../../../src/langrobot_mapscale/langrobot_mapscale/gyrobias.py)). Shorter stops could therefore cost heading accuracy.

**The long end of the mission has shrunk but not gone.** 98 % of the final floor was known after 193 to 273 s; the remaining 45 to 54 % of the mission brought 4.6 to 8.3 m² of floor and 20 to 24 points of photographed outline ([tail analysis](../../../../validation_logs/20261225/loss_study/q6_tail.out)). The literature names the same effect, with up to 71 % of the time going into the last 10 % of the area, and a learned stopping rule saved 32 to 37 % of the time for under 1 % of the map, with one LiDAR robot ([Luperto et al. 2024](https://arxiv.org/pdf/2406.13482)). Here the newest photo rules have already taken most of that gain: weak photo trips cost 112 s in `n7_fast3`, but only 8 to 16 s in the two newest runs.

## A joint plan with balanced tours beats fences and single goals

### Zero overlap would slow the team down

Overlap here means the share of 0.5 m floor squares driven by two or more robots: 29.9, 27.3, 20.6 and 18.6 % in the four runs. The common start explains only 1.6 to 3.4 points of it ([overlap analysis](../../../../validation_logs/20261225/loss_study/q3_overlap.out)). The rest comes from the order in which places are visited. The recordings show the price of removing it completely. The same goals were shared out again in 60 s windows, once for the shortest total way and once for the shortest longest tour ([factory and diamond](../../../../validation_logs/20261225/loss_study/q4b_a.out), [V runs](../../../../validation_logs/20261225/loss_study/q4b_b.out)):

| Run | Real robots and order, shortest ways | Least total way: way, overlap, longest tours | Balanced tours: way, overlap, longest tours |
|---|---|---|---|
| n7_fast3 | 551 m, 19.7 % | 368 m, 8.4 %, 200 m | 422 m, 11.4 %, **100 m** |
| n7_ware2 | 333 m, 16.9 % | 214 m, 5.9 %, 103 m | 236 m, 10.1 %, **50 m** |
| n7_ware_v1 | 354 m, 14.1 % | 256 m, 7.7 %, 139 m | 274 m, 11.8 %, **65 m** |
| n7_ware_v2 (tours use robot4 too) | 322 m, 18.5 % | 195 m, 6.1 %, 132 m | 216 m, 7.9 %, **57 m** |

"Longest tours" adds up the longest tour of each window and stands for time. The plan with the least overlap makes it 2.0 to 2.3 times as long. Published results point the same way. With five robots, the method with 9.4 % double-seen area needed 288.8 s, and the one with 35.7 % needed 107.8 s ([Jamwal et al. 2026](https://arxiv.org/pdf/2609.22726)); that study counts area seen twice, not driven twice. A realistic target is therefore the shortest time with **8 to 12 % of the floor driven twice**.

### Why the joint plan wins

The present allocator takes the cheapest pair of robot and place, but only among robots that are idle in that second. In 65 to 77 % of the cases that was exactly one robot ([code audit](notes/code_audit.md)), so in practice it works as "first come, first served". A better solver for the same question would change little: with one idle robot, the optimal assignment is the greedy one. The gain comes from putting all seven robots, driving ones included, into the problem, and from giving each a tour instead of a single goal.

| Option | Evidence for | Evidence against | Verdict |
|---|---|---|---|
| Present greedy choice, defects fixed | works today; four runs completed | first come, first served; 80 to 129 m of avoidable way | keep as the control |
| Fixed area per robot | simple, robust when radio fails | own LiDAR run: two robots drove 139 m each, three only 10 to 21 m ([5at](../../TEST_RESULTS.md)); areas already rejected for camera robots ([ADR 0009](../../adr/0009-fewer-pictures-and-no-areas-for-the-picture-round.md)) | no |
| Stronger push away from teammates | easy to add | own tests: doubling or tripling the price of taken floor brought nothing ([5cb, 5cd](../../TEST_RESULTS.md)); hurts in corridors ([Jamwal et al.](https://arxiv.org/pdf/2609.22726)) | no |
| Auction for single goals | no central computer | 0 to 2 % slower than central greedy ([RACER](https://arxiv.org/pdf/2209.08533)) | no |
| **Rolling balanced tours for all seven** | 25 to 27 % less time and 16 to 20 % less way than central greedy, 4 simulated drones, also flown with 2 and 3 real ones ([RACER](https://arxiv.org/pdf/2209.08533)); 23 to 33 % less way in our own hindsight test | no published test with car-like robots | **yes** |
| Learned or language-model planner | 9 % shorter than nearest-frontier ([MARVEL](https://arxiv.org/pdf/2502.20217)) | real tests only with 4 nano drones in 4 x 4 m | not now |

Two findings shape the design. Tours help only after the places have been divided among the robots: without that division they were slower than plain greedy in two of three worlds ([Bayer and Faigl](https://comrob.fel.cvut.cz/papers/auro26mre.pdf)). And groups of places must follow walls and racks: without its connectivity graph one planner needed 90.1 instead of 43.0 s ([C2-Explorer](https://arxiv.org/pdf/2603.07699)).

| Part of the plan | Rule | Reason |
|---|---|---|
| Places | One list for unknown floor and unphotographed pieces, each a position **with heading**; count only what the camera could see from there | today's expected floor gain is 4.5 to 6 times too high ([drive gains](../../../../validation_logs/20261225/loss_study/q8_more.out)) |
| Groups | Places joined by free floor belong together; a narrow aisle is one task, in at one end and out at the other | the car cannot turn round in it |
| Cost | Driving time with the 0.8 m turning radius and slow reverse gear, never straight-line distance | straight-line cost made missions 17 to 18 % longer in two indoor worlds ([Bayer and Faigl](https://comrob.fel.cvut.cz/papers/auro26mre.pdf)) |
| Sharing | Start from cheapest pairs, then swap places between pairs of robots; first shorten the latest finish, then the total way | one round of swaps came within 2.4 % of a full solver, 7 robots and 50 targets ([RACER](https://arxiv.org/pdf/2209.08533)) |
| Stability | Recompute on events; drop a goal when nothing is left to see from it; otherwise change only for a clear gain (proposal: 20 % and 3 s); never turn round inside an aisle | stable assignments saved 6 to 15 % ([SOAR](https://arxiv.org/html/2409.02738v1)); an early call-off rule here cost two robots 49 and 42 s ([5ba](../../TEST_RESULTS.md)) |
| Hand-over | Each robot holds its next two goals; planning and reservation run while it drives | removes most of the 6.5 s stop |
| End | A robot stops when no remaining place is worth its way | today's rule ends the round for everybody at once |

Pairwise swapping has a second advantage: the same step can later run between two robots without a central computer. The size of the gain in this hall is not known. The hindsight test knows goals up to 60 s early and ignores turning circles, so an online planner will save less. As a **target, not a forecast**, about 300 to 330 s in the warehouse is reasonable. That is the present 393 to 416 s minus two thirds of the stop saving and part of the balancing.

## Photos are near the minimum; camera position now limits quality

With the present photo rule, 170 of 198 and 172 of 198 photos would have been enough in the two newest runs. That is 14 and 13 % less, and the calculated lower limits are 168 and 172. Two older rule versions left 19 % (`n7_ware2`) and 36 % (`n7_fast3`) to gain ([photo sets](../../../../validation_logs/20261225/loss_study/q5_photos.out)). **Choose the delivered set after the mission** with a greedy cover, then remove the most redundant photo and undo that if a piece loses its cover. This keeps every finished piece and costs no driving. During the drive a photo costs almost nothing: a colour and depth pair is about 1.3 MB uncompressed (own calculation). The number matters later, because the memory for building the model grows with it: 11.4 GB for 50 photos and 40.6 GB for 200 in one network ([VGGT](https://arxiv.org/html/2503.11651v1)).

A larger cut needs a weaker requirement, not a better selection. One photo per piece would need only 133 and 130 photos in the two newest runs. The driving already follows that idea, since robots make trips only for pieces without any photo ([ADR 0012](../../adr/0012-one-pass-photos.md)). Whether the 3D model stays complete is open. An offline test found 79 % of the hall with one photo per wall piece against 86 to 95 % with two ([ADR 0010](../../adr/0010-positions-from-walls-and-shorter-missions.md)). Its settings differed between the rows and required at least two photos per point, a rule that has since changed. The photos of `n7_ware_v1`, thinned to 170 and to 133, can settle this without a simulation.

Accuracy matters more than count now. `n7_ware_v1` and `n7_ware_v2` both saved 198 photos, but the mean camera position error rose from 0.054 to 0.096 m, and the correct share of the 3D model fell from **96.8 to 87.2 %** ([5cg](../../TEST_RESULTS.md)). That fits a published result: RGB-D reconstruction with pose correction holds up to about 5 cm of pose error ([Neural RGB-D](https://ar5iv.labs.arxiv.org/html/2104.04532)). It is one uncontrolled pair of runs, and the second had a robot less, but it puts refining the camera positions before building the model ahead of any further change to the photo rule. Keep exploration first and photos second: a planner that merged both goals without a switch found less of the surface than exploration alone with a tilted camera, on about twice the way ([exploration and reconstruction study](https://arxiv.org/pdf/2404.10218)).

## Fourteen defects: repair the first six before anything else

The code was audited at commit 7c8f7d3. For this report the passages behind defects 1 to 5, 7 and 8 were read again and confirmed. "Recorded" means visible in a Gazebo run, "reproduced" means shown offline with the real code but never seen in a recorded run. Details and line numbers are in the [code audit](notes/code_audit.md).

| # | Defect | Shown by | Smallest fix |
|---|---|---|---|
| 1 | Nobody checks that a robot has its own map; the pose falls back to odometry without a word | recorded: robot4 in `n7_ware_v2`, 22 goals refused, 0 photos | start check: scan, own map, own SLAM position without fallback, one real plan |
| 2 | The health counter returns to zero when the robot creeps 0.3 m, so robot4 never passed 3 of 5 failures | recorded, replayed | second counter: goals refused in a row, not reset by moving |
| 3 | A drive cancelled or stopped in the half second before Nav2 accepts it is carried out anyway | reproduced | keep the request and cancel it as soon as it is accepted |
| 4 | A position that no longer updates is sent as fresh for up to 10 s, then jumps to odometry | reproduced | send nothing older than about 1 s; state the source, SLAM or odometry |
| 5 | While reversing, only one point behind the robot is checked | recorded: 0.039 m from a post, in no sensor cone for 1.4 s | check the whole outline against the map; allow less than 30° of error before a backward leg |
| 6 | A robot without a first scan counts as driving for ever, so the mission cannot end | reproduced | end the start creep after 40 s; require a scan before the start |
| 7 | The photo round closes while robots still explore, and never reopens | recorded: `n7_fast2`, 231 s without a planned photo | count running drives as exploring; reopen when new floor is given out |
| 8 | Looks into gaps are offered to the same robot every second | recorded, replayed: 2 looks instead of 4 | whoever was asked goes to the back |
| 9 | A robot in a narrow aisle is locked out by a teammate's claim nearby | recorded: 45 s, 46 refusals | inside an aisle, test only the others' goals, at 1.2 m |
| 10 | Refusals of one broken robot use up the whole team's tries for a place | recorded | count for the team only when two robots failed or one arrived |
| 11 | Two robots are sent to the same photo piece | recorded: 2 to 6 pairs per run | drop offers whose piece a running goal already covers |
| 12 | The allocator needs longer than its 1 s period, and messages wait in the queue | recorded: 1.2 to 1.7 s mean, 9 s at most (wall time) | compute in a worker thread; handle positions at once |
| 13 | A small frontier that was given up stays closed when it grows | recorded: 7.5 m long, 14 m² behind it | reopen after about 1 m of growth |
| 14 | A robot whose explorer hangs but still sends its position keeps its goal for 180 s, and the health check never hears of it | reproduced | treat the expired claim as a failed goal; time position and status separately |

**Defects 1 and 2 matter most for any result**, because they quietly turn a seven-robot experiment into a six-robot one. The silent SLAM node is not a single accident: in 3 of 66 seven-robot runs exactly one node never took in a scan, about 0.65 % of all node starts ([architecture notes](notes/ros_architecture_and_failures.md)). The most likely cause is an open shared-memory fault in Fast DDS that leaves a healthy process deaf without an error ([issue 6569](https://github.com/eProsima/Fast-DDS/issues/6569)). That is a hypothesis; a port marked "deleted" in `/proc/<pid>/maps` of the silent process would prove it. The guard works whatever the cause is. Before the mission starts it restarts only the silent node, at most three times, then starts without that robot and says so in the manifest. Today the waiting time for a missing robot is set to "for ever".

**Defects 3 and 5 matter most for safety.** In simulation the separation guard and the ultrasonic supervisor still stand behind them. The physical robot has no ultrasonic sensors, no emergency stop and an unchecked motor watchdog ([system design, section 10](../../system-design.md)). No multi-robot test on hardware should start before a distance-based stop exists there. Even in simulation the ultrasonic layer has a blind sector beside the body, and that is where the post passed ([near-collision study](../../../../validation_logs/20261225/loss_study/q7b_cones.out)).

**Defect 12 is hidden by the simulator.** The runs went at 0.13 to 0.14 of real time, so a 1.3 s decision took only about 0.18 s of simulated time. In a stand-in test at real speed, a node with that load handled 48 of 732 messages. Without Gazebo on the same computer, ranking costs 0.14 to 0.33 s per idle robot, so one or two idle robots fit into a second and seven do not ([code audit](notes/code_audit.md)). A joint planner needs even more computing, so this fix must come before it.

## Same core in simulation and reality, changed in small steps

The project already has the right base: logic without ROS in tested modules, one launch per computer, wheel and gyro odometry, removal of teammates from the scan, and errors of a real camera in the simulated scan. What is missing is a clear edge. The established pattern puts an adapter at each port, so that the core never knows which device or simulator is attached ([Cockburn](https://alistair.cockburn.us/hexagonal-architecture/)); `ros2_control` does this for the wheels. The allocator breaks the project's own rule of thin nodes: it is one class with 1532 lines that handles eight kinds of goals, failures, the end of the mission, markers and statistics. Several defects sit where one kind of goal was forgotten in one of its lists.

| Part | One task | ROS |
|---|---|---|
| Robot readiness, one per robot | Is this robot fit for work: scan, map, position, plan | thin node, tested logic |
| Team state | Positions with age and source, health, claims | no |
| Goal ledger | One table of goal kinds and one way to give, renew, cancel and close a goal | no |
| Joint planner | Places and robots in, ordered tours out | no |
| Photo round | What is missing, what is running, when it ends | no |
| Allocator node | Topics, parameters, timer, worker thread | yes |

**Central planning is the right choice for one hall**, provided each robot can continue alone. Simulated teams needed a radio range of only about 30 % of the building's diameter to match unlimited range ([Burgard et al. 2005](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/burgard05tro.pdf)). The station remains a single point of failure, as the project's own design document says. Goals held on the robot, claims that expire and local collision safety limit the damage; robot-to-robot swapping can replace the station later. Field teams separate "alive" from "fit for work" in the same way: Open-RMF takes a faulty robot out of the assignment explicitly ([RobotUpdateHandle](https://github.com/open-rmf/rmf_ros2/blob/humble/rmf_fleet_adapter/include/rmf_fleet_adapter/agv/RobotUpdateHandle.hpp)).

Five simulation shortcuts will break on real robots. Start positions are exact today; field teams used markers with known coordinates at the start ([CERBERUS](https://arxiv.org/abs/2201.07067)). The clock is shared, so real robots need time synchronisation. The present message profile allows only one computer, and discovery by multicast is unreliable over Wi-Fi ([Fast DDS](https://github.com/eProsima/Fast-DDS-docs/blob/v2.6.10/docs/fastdds/use_cases/wifi/wifi.rst)). Drift is the most dangerous: in one simulated study, teams that shared positions did worse than robots working alone once drift passed 1.5 % of the way driven ([Bayer and Faigl](https://comrob.fel.cvut.cz/papers/auro26mre.pdf)). Finally, the D455's noise reached about 3 % at 4 m in an independent test ([camera comparison](https://arxiv.org/pdf/2501.07421)), so near photos should count more than far ones. Its colour sensor has a global shutter, but turning at 0.6 rad/s with 33 ms exposure still smears the picture by about 7 pixels (own calculation), so exposure must be limited to about 10 ms.

| Step | Content | Proof before the next step |
|---|---|---|
| 1 | Defects 1 to 6, one commit and one test each | each test fails on the old code; recorded runs replayed. The audit's test scripts lie in a temporary folder and must be moved into the repository first |
| 2 | Defects 7 to 14, worker thread first | replay of recorded maps; allocator tested at real-time speed |
| 3 | Split the allocator without changing behaviour | same orders as before on 3 to 5 recorded runs; whether the recordings hold every input is not checked yet |
| 4 | Prepare the next goal while driving | heading error with shorter stops measured on recorded data |
| 5 | Joint planner, with the old one kept as a switch | offline missions, both halls, several starts, old against new |
| 6 | One Gazebo run per hall, only with the owner's go-ahead | RViz check; manifest shows seven working robots |

One Gazebo run cannot decide between two planners. Equal missions differ by 10 to 60 s by chance. With a spread of 50 s, showing a 60 s gain takes about 11 missions on each side (own calculation, 5 % error, 80 % power), so the choice has to fall offline. The offline simulator has limits of its own. It gives the nodes no computing time, so it cannot show the gain of step 4 or defects 3, 4 and 12. Until 2026-12-25 its robots also arrived about 69° off their goal heading, against 7 to 14° in Gazebo ([5cf](../../TEST_RESULTS.md)). The offline part of the earlier decision against areas was made with that error; the uneven LiDAR run in Gazebo was not.

## Conclusion

The three wishes, least time, no double driving and few photos, pull against each other less than expected, because the largest loss belongs to none of them: robots stand and wait for a decision that could have been made while they were driving. Judge the team by the time at which the **last** robot finishes, with double-driven floor and delivered photos as limits beside it. Optimising either of those two alone would make the mission longer or the 3D model worse.

The harder lesson concerns evidence. A simulation at one seventh of real time hides a planner that is too slow, and a robot that sends messages looks healthy although it has done nothing. Until each run proves that seven robots worked, and until the allocator keeps up at real speed, a better planner could be neither shown nor trusted. That is why the plain repairs come before the interesting algorithm.
