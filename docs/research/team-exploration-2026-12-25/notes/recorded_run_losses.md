# Where time, driving and photos are lost in four recorded seven-robot runs

**Label for everything here: OFFLINE ANALYSIS of GAZEBO recordings of 2026-12-25. No new Gazebo run, no ROS launch. Not real-robot evidence.**
One run per setting: the numbers describe these four runs. Differences between runs are not effects of a formation or of a code version.

Runs (folder `../../../../../validation_logs/20261225/sector_division/`):

| | n7_fast3 | n7_ware2 | n7_ware_v1 | n7_ware_v2 |
|---|---|---|---|---|
| World, formation | factory, wedge | warehouse, diamond | warehouse, V | warehouse, V |
| Mission time | 565 s | 393 s | 416 s | 402 s |
| Log time minus mission time (`t_start` in run.json) | 12 s | 11 s | 12 s | 12 s |
| Way of the team | 665 m | 436 m | 448 m | 435 m |
| Photos | 499 | 251 | 198 | 198 |
| Note | older photo rule (2 photos per piece also for trips) | jam of robot1 and robot2 | - | robot4 had no map; 6 robots at work |

All times below are mission times (0 = start) unless "log time" is written. Scripts and outputs: `../../../../../validation_logs/20261225/loss_study/`
(`qN_*.py` writes `qN_*.out`; `common.py` is the shared loader).

Checks of the method: the way per run computed here (665, 436, 448, 435 m) equals `metrics.json`; the photo rule applied to the recorded photos and the last map gives 1530, 1228, 1188 and 1230 complete pieces, the
planner itself said 1530, 1228, 1188 and 1231 at the end of the runs.

## Ranked list: what are the largest avoidable losses, and what would each save?

### Takeaway
In every run the team drove only about half of its robot-seconds. The largest losses are (1) which robot drives to which goal and in what order, (2) about 6.5 s of standing between two goals, about 19 to 22 % of all
robot-seconds, and (3) robots that are finished while one or two others still work. Cancelling goals that somebody else has already seen would save little in these runs.

### Cited Findings
"Mission at most ... shorter": every robot's own time line is shortened by the time that would fall away; the mission then ends with the last robot. That robots wait for each other's map is **not** modelled, so these
are **upper limits**, and they do not add up. Sources: [q9_savings.out](../../../../../validation_logs/20261225/loss_study/q9_savings.out),
[q4b_a.out](../../../../../validation_logs/20261225/loss_study/q4b_a.out), [q4b_b.out](../../../../../validation_logs/20261225/loss_study/q4b_b.out),
[q8_more.out](../../../../../validation_logs/20261225/loss_study/q8_more.out). Order of the columns: n7_fast3 / n7_ware2 / n7_ware_v1 / n7_ware_v2.

| Rank | Loss | Size in the runs | Would save at most |
|---|---|---|---|
| 1 | Goals given one at a time to single robots, not as joint tours | same goals, shortest ways, the robots and order that really happened: 551 / 333 / 354 / 322 m | with the goals of each 60 s shared out jointly: 129 / 97 / 80 / 106 m less way (23 / 29 / 23 / 33 %), overlap of the ways 19.7 -> 11.4, 16.9 -> 10.1, 14.1 -> 11.8, 18.5 -> 7.9 % |
| 2 | Stop-to-go gap at every goal (settle 3 s, idle, plan, reserve): median 6.5 s | 745 / 562 / 646 / 530 robot-seconds above 1 s per gap = 19 / 20 / 22 / 19 % of all | 122 / 96 / 99 / 90 s of mission time, if the gap were 1 s |
| 3 | Uneven end: robots stand after their last useful drive | 622 / 425 / 313 / 524 robot-seconds (n7_ware_v2 includes robot4 for the whole mission) | perfect sharing of the same work: 74 / 61 / 20 / 38 s; ending 5 s after the last drive: 13 / 12 / 23 / 9 s more |
| 4 | Photo trips that show at most 5 pieces nobody had photographed | 15 / 14 / 16 / 4 trips, 125 / 76 / 70 / 17 m | 112 / 84 / 16 / 8 s and that way; price: outline on at least one photo 98.1 -> 96.4, 91.2 -> 89.3, 90.3 -> 85.8, 91.7 -> 90.9 % |
| 5 | Exploring drives with under 1 m2 of new floor and at most 5 newly photographed pieces | 22 / 11 / 11 / 8 drives, 98 / 56 / 71 / 70 m | 33 / 0 / 6 / 29 s; price: 3.2 / 2.7 / 2.7 / 3.9 m2 of floor (0.6 to 0.9 %) and 0.5 to 1.0 points of outline |
| 6 | Driving backward (limit 0.25 m/s) and detours of the car | 125 / 78 / 85 / 47 m backward; 80 / 47 / 49 / 42 m longer than the shortest way | 41 / 12 / 10 / 7 s if the same way were driven forward |
| 7 | Idle, no goal offered, before the last useful drive | 182 / 201 / 266 / 248 robot-seconds | 42 / 28 / 24 / 59 s |
| 8 | Routes refused because of a teammate, and the waits after it | 196 / 133 / 204 / 85 robot-seconds | 24 / 4 / 6 / 12 s |
| 9 | Goals already seen before the robot arrives | 36 / 51 / 135 / 17 s, 15 / 22 / 49 / 5 m driven after that | about these robot-seconds; small |

Photos cost storage and later computing, not mission time, except the trips made for them: 36 / 19 / 14 / 13 % of the saved photos could be left out without losing one complete piece
([q5_photos.out](../../../../../validation_logs/20261225/loss_study/q5_photos.out)).

### Inferences
- Rank 1 acts on way and overlap, rank 2 on time. They are independent and together the best pair: fewer, longer tours per robot also mean fewer stops.
- Rank 2 needs no better plan. The next goal can be asked for, planned and reserved while the robot still drives. If the 3 s of settling must stay, about 3.5 of the 6.5 s can still overlap with it: about two thirds of the
  saving. Whether slam_toolbox needs the 3 s was not tested here.
- Rank 3 is a result of rank 1: the allocator minimises the cost of the next goal, not the time at which the last robot finishes.
- Rank 4 and 5 are known only afterwards. A rule in the program can catch part of them.

### Gaps
- The savings are from hindsight on one run per setting. A closed-loop test (fastsim with several seeds, then one Gazebo run) is needed to know what remains.
- Rank 4 in n7_fast3 also takes away 12.1 m2 of floor (2.4 %) that those trips saw first; the coverage check (98 %) would then fail unless somebody else saw it.

## How do the robot-seconds and the metres split into causes, and when?

### Takeaway
Driving at 0.1 m/s or more to a frontier or a photo place takes 34 to 42 % of the robot-seconds. The standing between two goals takes 18 to 21 %, standing after the last useful drive 11 to 19 %.

### Cited Findings
Robot-seconds (7 robots x mission time), grouped from [q1_time.out](../../../../../validation_logs/20261225/loss_study/q1_time.out) (explorer_states.csv + allocation.jsonl + truth.csv at 10 Hz):

| Cause | n7_fast3 | n7_ware2 | n7_ware_v1 | n7_ware_v2 |
|---|---|---|---|---|
| Drive to a frontier, 0.1 m/s or faster | 953 (24.1 %) | 689 (25.0 %) | 725 (24.9 %) | 816 (29.0 %) |
| Drive to a photo place, 0.1 m/s or faster | 710 (17.9 %) | 425 (15.4 %) | 433 (14.9 %) | 146 (5.2 %) |
| Turning, starting, stopping slower than 0.1 m/s in a drive | 209 (5.3 %) | 145 (5.3 %) | 177 (6.1 %) | 134 (4.8 %) |
| Normal stop between goals: settle 3 s, goal sent, plan, reserve | 729 (18.4 %) | 520 (18.9 %) | 600 (20.6 %) | 500 (17.8 %) |
| Idle, no goal offered | 182 (4.6 %) | 201 (7.3 %) | 266 (9.1 %) | 248 (8.8 %) |
| Goal refused or blocked, waiting to plan again | 196 (5.0 %) | 133 (4.8 %) | 204 (7.0 %) | 85 (3.0 %) |
| Start drive (moving, standing, not started) | 332 (8.4 %) | 200 (7.3 %) | 162 (5.6 %) | 165 (5.9 %) |
| Making way, creeping | 24 (0.6 %) | 15 (0.5 %) | 33 (1.1 %) | 197 (7.0 %) |
| After its last useful drive | 622 (15.7 %) | 425 (15.4 %) | 313 (10.7 %) | 524 (18.6 %) |
| Sum | 3956 | 2752 | 2913 | 2815 |

Metres (same source, rounded):

| Cause | n7_fast3 | n7_ware2 | n7_ware_v1 | n7_ware_v2 |
|---|---|---|---|---|
| To frontiers | 368 | 268 | 273 | 324 |
| To photo places | 234 | 133 | 137 | 47 |
| Start drive | 42 | 19 | 19 | 19 |
| During plan or reserve (the state is reported up to 1 s late) | 17 | 11 | 13 | 12 |
| Making way, creeping | 5 | 3 | 6 | 32 |

- **Stop-to-go gap:** when nothing was refused, a robot stood 6.5 s in the median between two drives (mean 6.8 to 8.3 s), 99 / 75 / 68 / 68 times, 672 / 538 / 552 / 562 robot-seconds together. A drive itself lasts
  only 7.5 to 11.8 s in the median — [q1b_detail.out](../../../../../validation_logs/20261225/loss_study/q1b_detail.out). The code explains it: `settle_time` 3.0 s, a state machine that ticks every 0.5 s, an
  allocator that runs once a second — [explorer.py](../../../../src/langrobot_mapscale/scripts/explorer.py)
- **Real speed:** 0.31 to 0.34 m/s on average in the DRIVE state, the commanded speed is 0.45 m/s. Lost against 0.45 m/s: 542 / 367 / 426 / 285 s. Of these: backward 227 / 144 / 158 / 65 s, slower than 0.1 m/s
  192 / 132 / 162 / 129 s, curves 83 / 62 / 66 / 60 s — [q8_more.out](../../../../../validation_logs/20261225/loss_study/q8_more.out)
- **Slower than 0.1 m/s inside a drive:** last 1.5 s of a drive 82 / 57 / 70 / 59 s, turning 65 / 38 / 39 / 40 s, first 1.5 s 23 / 22 / 31 / 17 s, held by the separation guard only 1 / 7 / 0 / 0 s
  — [q1b_detail.out](../../../../../validation_logs/20261225/loss_study/q1b_detail.out)
- **Held by teammates:** routes were refused 50 / 40 / 48 / 27 times: 34 / 29 / 38 / 9 because of a teammate's route, 16 / 11 / 10 / 18 because of a parked teammate. The separation guard acted for 30 / 71 / 1 / 8 s in all
  — [q1b_detail.out](../../../../../validation_logs/20261225/loss_study/q1b_detail.out)
- **Goals not reached:** 14 / 13 / 10 / 10 blocked by a teammate, 3 / 4 / 6 / 2 refused by the planner (n7_ware_v2: 22 more for robot4) — [q1b_detail.out](../../../../../validation_logs/20261225/loss_study/q1b_detail.out).
  Drives that began and did not reach their goal: 3 / 7 / 4 / 4 with 27 / 48 / 22 / 23 m — [q8_more.out](../../../../../validation_logs/20261225/loss_study/q8_more.out)
- **Idle without a goal:** most spells are up to 2.5 s (119 of 127, 90 of 97, 87 of 104, 68 of 84). The few longer ones hold 67 of 182, 96 of 201, 162 of 266 and 181 of 248 s. Longest: robot3 58 s from 312 s (n7_ware2), robot5
  38 s from 298 s (n7_ware_v2), robot7 28 s from 196 s (n7_ware_v1) — [q1_time.out](../../../../../validation_logs/20261225/loss_study/q1_time.out)
- **When:** exploring drives peak at 100 to 150 s in n7_ware2 and n7_ware_v1, at 100 to 300 s in n7_fast3 and 50 to 250 s in n7_ware_v2. Refused routes: n7_fast3 mainly 250 to 350 s, n7_ware2 100 to 150 and 250 to 350 s, n7_ware_v1 150 to 300 s. Standing after the last useful drive starts at 200 s in n7_ware2,
  350 s in n7_ware_v1 and 400 s in n7_fast3 — tables per 50 s in [q1_time.out](../../../../../validation_logs/20261225/loss_study/q1_time.out)
- **Start:** the start drive cost 332 robot-seconds for 42 m in the factory (wedge), 162 to 200 for 19 m in the warehouse — [q1_time.out](../../../../../validation_logs/20261225/loss_study/q1_time.out)
- **robot4 of n7_ware_v2 did not stand still:** without any position it crept 9 times, 136 s, 19.3 m, and 3 goals of teammates were blocked because of it — [q8_more.out](../../../../../validation_logs/20261225/loss_study/q8_more.out).
  [TEST_RESULTS.md 5cg](../../../../docs/TEST_RESULTS.md) says only that it was out from the first second

### Inferences
- The separation guard is not what costs time. Refused routes and the pause at every goal are.
- A robot without a map that keeps creeping is a safety matter as well: only the ultrasonic sensors guard it.

### Gaps
- Whether the 0.45 m/s could be held better in curves was not studied (protected Nav2 settings).
- States arrive with up to 1 s of delay; single classes can be wrong by about that much per change of state.

## How much new floor did each exploring drive bring, and what would cancelling have saved?

### Takeaway
A third of the exploring drives (34 to 42 %) brought under 1 m2 of new floor. Together they brought 1.2 to 2.2 % of the hall for 41 to 51 % of the exploring way. The allocator promised 4.5 to 6 times more new floor than there was.
Goals that were already seen before arrival are rare: 5 to 7 per run.

### Cited Findings
Method: a floor cell counts for the robot whose own map knew it first (5 s snapshots, same snapshot = shared), and for the drive during which that happened — [q2_gain.py](../../../../../validation_logs/20261225/loss_study/q2_gain.py)

| | n7_fast3 | n7_ware2 | n7_ware_v1 | n7_ware_v2 |
|---|---|---|---|---|
| New floor by exploring drives | 437 m2, 367 m | 364 m2, 268 m | 352 m2, 273 m | 334 m2, 324 m |
| New floor by the start drives | 59 m2 | 42 m2 | 47 m2 | 56 m2 |
| New floor by photo trips | 18 m2, 234 m | 7 m2, 133 m | 16 m2, 137 m | 24 m2, 47 m |
| Exploring drives, all | 86 | 59 | 58 | 61 |
| ... under 0.25 m2 | 18, 70 m | 13, 89 m | 12, 55 m | 6, 58 m |
| ... under 1 m2 | 36, 164 m, 502 s | 20, 111 m, 326 s | 21, 138 m, 421 s | 21, 157 m, 424 s |
| ... new floor of those under 1 m2 | 11.2 m2 (2.2 %) | 5.1 m2 (1.2 %) | 6.7 m2 (1.6 %) | 8.3 m2 (2.0 %) |
| ... pieces first photographed on those | 239 | 121 | 152 | 224 |
| New floor the allocator expected (`gain_m2`), sum | 2658 m2 | 1648 m2 | 1685 m2 | 1921 m2 |
| Correlation expected / really new | 0.36 | 0.48 | 0.38 | 0.56 |
| Robots that have an average floor cell in their own map | 3.43 | 3.43 | 3.48 | 3.21 |

Sources: [q2_gain.out](../../../../../validation_logs/20261225/loss_study/q2_gain.out), [q8_more.out](../../../../../validation_logs/20261225/loss_study/q8_more.out)

- **Why they brought little:** no real floor was left there (under 0.25 m2 within 3 m of the frontier): 17 / 4 / 6 / 3 drives with 76 / 23 / 22 / 22 m; a leftover of 0.25 to 1 m2: 5 / 5 / 6 / 9 drives; 1 m2 or more was there, but
  others or an earlier view got it: 14 / 11 / 9 / 9 drives with 60 / 55 / 86 / 48 m — [q8_more.out](../../../../../validation_logs/20261225/loss_study/q8_more.out)
- **They were promised much:** the drives under 1 m2 had an expected gain of 21 to 25 m2 each — [q8_more.out](../../../../../validation_logs/20261225/loss_study/q8_more.out)
- **When:** under 1 m2 are 0 of the drives started in the first minute, 4 of 22 / 4 of 18 / 4 of 18 in the second (warehouse), but 8 of 11 / 5 of 6 / 9 of 13 from 180 to 240 s — [q2_gain.out](../../../../../validation_logs/20261225/loss_study/q2_gain.out)
- **Seen before arrival:** 90 % of the target floor (within 1.5 m of the frontier) was on the merged map at least 1 s before arrival in 7 / 5 / 7 / 6 drives; after that they still drove 36 / 51 / 135 / 17 s and 15 / 22 / 49 / 5 m
  — [q8_more.out](../../../../../validation_logs/20261225/loss_study/q8_more.out). With 70 % instead of 90 %: 9 / 10 / 12 / 13 drives, 46 / 72 / 177 / 56 s (same source)
- **Seen by a teammate while the robot itself had not seen it:** 1 / 1 / 3 / 0 drives, 12 / 26 / 107 / 0 s, 5 / 12 / 38 / 0 m. Largest: robot3 of n7_ware_v1, from 182 s, 46 s and 18 m — [q2_gain.out](../../../../../validation_logs/20261225/loss_study/q2_gain.out)
- The option `release_stale_claims` exists and was off in these runs — [allocator.json of n7_ware_v1](../../../../../validation_logs/20261225/sector_division/n7_ware_v1/allocator.json)

### Inferences
- The expected gain counts all unknown space within 5 m, also inside racks and behind walls. That makes a leftover look as valuable as an open aisle. A better estimate (only what the camera could see from the goal) attacks 76 / 23 / 22 / 22 m of
  drives to places with nothing left.
- These drives are not worthless: they took 121 to 239 first photos of pieces. Leaving them out must be weighed together with the photos (rank 5 of the list does that).

### Gaps
- Maps are stored every 5 s and slam_toolbox adds a view only after 0.5 m of motion: a goal seen less than about 5 s before arrival is not found.

## Which robots, places and minutes make the overlap, and what is the lower bound?

### Takeaway
The common start explains only 1.6 to 3.4 points of the 19 to 30 % overlap. In the two older runs photo trips make 10.8 and 18.1 points; in the V runs exploring makes 12 and 14. The same goals could be served with 36 to 40 % of the
real way if everything were known beforehand, and with 50 to 63 % if the order of discovery is kept in steps of 60 s.

### Cited Findings
Squares of 0.5 m driven by two or more robots, position every 0.5 s: 29.9 / 27.3 / 20.6 / 18.6 %. **The 31.4 % for n7_fast3 in TEST_RESULTS.md was counted at 20 Hz, the other three at 2 Hz.** At 20 Hz all four are 31.4 / 29.7 / 23.1 / 20.4 %
— [q3_overlap.out](../../../../../validation_logs/20261225/loss_study/q3_overlap.out), [ov_20hz.out](../../../../../validation_logs/20261225/loss_study/ov_20hz.out),
[TEST_RESULTS.md](../../../../docs/TEST_RESULTS.md)

What the second robot did (points, sum = the overlap; the direction is compared with the first robot's pass) — [q3_overlap.out](../../../../../validation_logs/20261225/loss_study/q3_overlap.out):

| | n7_fast3 | n7_ware2 | n7_ware_v1 | n7_ware_v2 |
|---|---|---|---|---|
| Common start (start area or start drive) | 2.4 | 3.4 | 1.6 | 2.1 |
| Exploring, same direction (follows a teammate) | 3.5 | 6.6 | 6.2 | 4.7 |
| Exploring, opposite direction (same aisle back) | 2.5 | 2.5 | 1.9 | 4.0 |
| Exploring, crossing | 3.2 | 3.9 | 3.9 | 5.4 |
| Photo trip, same direction | 5.3 | 2.7 | 0.7 | 0.7 |
| Photo trip, opposite direction | 8.1 | 5.0 | 2.3 | 0.3 |
| Photo trip, crossing | 4.7 | 3.1 | 3.6 | 0.7 |
| Making way, creeping | 0.2 | 0.2 | 0.4 | 0.6 |

- **Metres:** on floor that a teammate had driven before 162 / 105 / 88 / 74 m (24 / 24 / 20 / 17 %), on the robot's own floor again after more than 10 s 63 / 40 / 34 / 39 m (8 to 9 %) — [q3_overlap.out](../../../../../validation_logs/20261225/loss_study/q3_overlap.out)
- **Photo trips in n7_fast3:** 111 of 237 m on floor of a teammate; exploring drives 46 of 380 m (same source)
- **Pairs with most shared squares:** 1-3 (37), 4-7 (31), 1-5 (24) in n7_fast3; 3-5 (20), 5-6 (20), 1-2 (19) in n7_ware2; 1-6 (18), 2-3 (13) in n7_ware_v1; 3-5 (27), 2-6 (20) in n7_ware_v2. No pair dominates (same source)
- **Minutes of the second pass (counted from 1):** n7_fast3 183 of 279 squares in minutes 6 to 8 (300 to 480 s); n7_ware2 spread over minutes 3 to 6; n7_ware_v1 minutes 3 (38) and 6 (44); n7_ware_v2 minutes 4 and 5 (86 of 130) (same source)
- **Places:** n7_fast3: the 4 x 4 m blocks at (24,4), (12,12), (8,4), (24,12): 38 to 63 % of their squares driven twice. Warehouse: the aisle x 8 to 20, y 0 to 4 (29 to 48 % per block in n7_ware_v1 and
  n7_ware2) and the area round the start, x -4 to 4, y -4 to 4 (same source)

Lower bounds of the way. Same goals as in the run (all reached goals), shortest ways on the last map with 0.28 m clearance, starts as in the run; tours by greedy insertion, 2-opt, relocation and ruin-and-recreate (OR-tools is not installed) —
[q4_tour.py](../../../../../validation_logs/20261225/loss_study/q4_tour.py), `q4_tour_<run>.out`, `q4b_a.out`, `q4b_b.out`:

| [m] | n7_fast3 | n7_ware2 | n7_ware_v1 | n7_ware_v2 (*) |
|---|---|---|---|---|
| Goals | 111 | 78 | 84 | 69 |
| Real way | 665 | 436 | 448 | 435 |
| Same robots, same order, shortest ways | 551 | 333 | 354 | 322 |
| Joint tours per 30 s window | 443 | 253 | 317 | 237 |
| **Joint tours per 60 s window** | **422** | **236** | **274** | **216** |
| Joint tours per 120 s window | 389 | 204 | 244 | 201 |
| Joint tours, everything known, longest tour as short as possible | 250 | 174 | 179 | 155 |
| ... its longest tour | 36 | 27 | 26 | 25 |
| ... overlap of its ways | 1.1 % | 4.1 % | 3.0 % | 2.1 % |
| Joint tours, everything known, least sum | 202 | 139 | 151 | 120 |
| Strict bound (shortest forest; no tour can be shorter) | 181 | 128 | 137 | 112 |
| Real longest robot | 112 | 81 | 74 | 77 |

(*) The tours use robot4 too, which was out in the run: too good for this run.

- **From the real way to the shortest ways of the same goals: 114 / 103 / 94 / 113 m.** Of these are detours on reached goals 80 / 47 / 49 / 42 m, mostly on paths with a backward leg; the rest is the start drive, goals not reached and
  creeping — [q8_more.out](../../../../../validation_logs/20261225/loss_study/q8_more.out)
- **Tours over the places of the smallest photo sets** (complete pieces stay complete), everything known: 290 / 205 / 198 / 190 m, longest 42 / 30 / 29 / 29 m — `q4_tour_<run>.out` in the
  [loss_study folder](../../../../../validation_logs/20261225/loss_study/)

### Inferences
- **The gap a joint tour assignment can close at most:** 80 to 129 m of way when it plans only what is known within the same minute, 159 to 301 m if everything were known (real order with shortest ways minus joint tours). An online method that serves the
  same goals will probably save less than the first number, because the window lets it know goals up to 60 s early.
- Overlap is mainly a question of order, not of floor plan: the tours over the same goals overlap only 1 to 4 %, although all seven start at one place. With discovery order kept (60 s) 8 to 12 % remain.
- "Exploring, same direction" is the largest exploring part in three runs: a robot follows a teammate through the same aisle to a frontier farther on. A route cost for floor that teammates have driven was tried offline and not kept (TEST_RESULTS.md 5cd); a joint
  assignment avoids it by giving the far goal to the robot that is already there.

### Gaps
- Turning circles, teammates in the way and the heading at the goal are not in the tours. The real way of a car is longer: on the reached goals of the runs 12 to 14 % of the way was detour (80 of 574, 47 of 354, 49 of 388, 42 of 347 m driven).
- The windowed bound takes the goals of the run as given. A better assignment would also create other goals.

## How many photos could be left out, and which part of the mission made them?

### Takeaway
With the project's own rule 317 of 499, 203 of 251, 170 of 198 and 172 of 198 photos would have been enough: 36, 19, 14 and 13 % less. With one photo per piece 208, 139, 133 and 130 (58, 45, 33, 34 % less). Two thirds to four fifths of the photos came from
exploring drives.

### Cited Findings
Rule: 0.25 m pieces of outline need 2 photos, 1 m squares of floor 1; seen from 0.6 to 4 m (floor 1.6 to 3.5 m), at most 65 degrees slant; last merged map, camera places as the robots believed them. "Bound": no smaller set exists (linear program) —
[q5_photos.out](../../../../../validation_logs/20261225/loss_study/q5_photos.out)

| | n7_fast3 | n7_ware2 | n7_ware_v1 | n7_ware_v2 |
|---|---|---|---|---|
| Photos saved | 499 | 251 | 198 | 198 |
| Enough so that complete pieces stay complete (bound) | 317 (313) | 203 (203) | 170 (168) | 172 (172) |
| ... and pieces with one photo keep it (bound) | 319 (315) | 206 (206) | 174 (173) | 177 (177) |
| One photo per piece that has any (bound) | 208 (195) | 139 (138) | 133 (130) | 130 (129) |
| One photo per outline piece, floor not asked | 172 (161) | 106 (104) | 101 (99) | 106 (105) |
| Outline with at least 1, at least 2 photos | 98.1, 90.1 % | 91.2, 78.9 % | 90.3, 73.0 % | 91.7, 70.8 % |
| Photos per outline piece, mean | 3.8 | 2.7 | 2.3 | 2.1 |
| Photos from exploring drives | 338 | 179 | 128 | 158 |
| Photos from photo trips | 118 | 59 | 54 | 24 |
| Photos before and during the start, creeping, making way | 43 | 13 | 16 | 16 |
| Photos after the last exploring goal was given | 106 | 18 | 16 | 14 |

- **Photos of trips are the less replaceable ones:** of the smallest set, 91 of 118 / 55 of 59 / 51 of 54 / 23 of 24 trip photos are kept, but 213 of 338 / 142 of 179 / 108 of 128 / 139 of 158 exploring photos (same source)
- **Yield of the photo trips:** 28 / 26 / 30 / 12 trips, 234 / 133 / 137 / 47 m, first photo of 265 / 176 / 263 / 126 pieces. Trips with at most 5 new pieces: 15 / 14 / 16 / 4 with 125 / 76 / 70 / 17 m —
  [q6_tail.out](../../../../../validation_logs/20261225/loss_study/q6_tail.out)

### Inferences
- The rule for saving photos is already close to the best in the last three runs (13 to 19 % of the photos could go). A large step further needs a different requirement (one photo per piece), not a better selection.
- The hindsight saving can be had without any risk for the mission: choose the smallest set **after** the run from the saved photos. That makes the 3D step smaller, not the drive.

### Gaps
- What a single photo per piece does to the 3D model was not computed. The one comparison on record: n7_ware_v1 with 53 photos fewer than n7_ware2 found 2.6 points less of the hall (TEST_RESULTS.md 5ce; two different runs).
- The smallest set is chosen from the photos that were taken; other camera places could need fewer.

## What happens in the tail of the mission?

### Takeaway
98 % of the final floor was known after 193 to 273 s. The rest of the mission, 179 to 292 s, was 45 to 54 % of the mission time and brought 4.6 to 8.3 m2 of floor and 20 to 24 points of outline on photos.

### Cited Findings
Share of the final floor on the merged map, 5 s steps — [q6_tail.out](../../../../../validation_logs/20261225/loss_study/q6_tail.out):

| | n7_fast3 | n7_ware2 | n7_ware_v1 | n7_ware_v2 |
|---|---|---|---|---|
| 90 % / 95 % / 98 % after | 213 / 248 / 273 s | 149 / 199 / 209 s | 153 / 173 / 193 s | 163 / 193 / 223 s |
| From 90 % / 95 % / 98 % to the end | 352 / 317 / 292 s | 244 / 194 / 184 s | 263 / 243 / 223 s | 239 / 209 / 179 s |
| Last exploring goal given | 335 s | 280 s | 333 s | 329 s |
| Last photo; photo round over; end | 546; 512; 565 s | 376; 375; 393 s | 382; 406; 416 s | 387; 383; 402 s |
| 98 % to the last exploring goal | 62 s, 83 m, 5.1 m2, 44 photos | 71 s, 90 m, 4.2 m2, 49 photos | 140 s, 160 m, 7.6 m2, 46 photos | 106 s, 146 m, 4.8 m2, 37 photos |
| Last exploring goal to the last photo | 211 s, 234 m, 105 photos | 96 s, 69 m, 17 photos | 49 s, 48 m, 15 photos | 58 s, 29 m, 13 photos |
| Last photo to the end | 19 s | 17 s | 34 s | 15 s |

- **What the robots did from the last exploring goal to the last photo:** stood finished 33 / 41 / 26 / 53 % of the robot-seconds, drove to photo places 41 / 23 / 41 / 10 %, idle without a goal 5 / 11 / 9 / 8 %, refused or waiting 3 / 8 / 2 / 2 %
  — [q6_tail.out](../../../../../validation_logs/20261225/loss_study/q6_tail.out)
- **When each robot finished:** 412 to 547 s (n7_fast3), 231 to 376 s (n7_ware2), 347 to 388 s (n7_ware_v1), 305 to 388 s (n7_ware_v2 without robot4) — [q9_savings.out](../../../../../validation_logs/20261225/loss_study/q9_savings.out)
- **Last trips:** n7_fast3: robot4 472 to 490 s for 1 photo and no new piece, robot1 512 to 547 s for 1 photo and 1 new piece. n7_ware2: robot2 346 to 376 s for 2 photos and 3 new pieces, called off
  — [q6_tail.out](../../../../../validation_logs/20261225/loss_study/q6_tail.out)

### Inferences
- The tail has two halves with different cures: until the last exploring goal, small leftovers of floor far apart (a tour through all leftovers and photo places at once, given out jointly); after it, a few robots finish while others stand.
- From 98 % on, floor and photos should be one list of places. In n7_ware_v1 the team drove 160 m for 7.6 m2 of floor and 46 photos, then 48 m more for 15 photos.

### Gaps
- "98 %" is against the last merged map, not against the true hall; the official score of the last maps is 99.47 to 99.86 % of the true reachable floor.

## The near-collision of robot1 in n7_ware_v2: which part drove, and what did the ultrasonic sensors see?

### Takeaway
Nav2's path follower drove the second, backward leg (1.33 m, 0.25 m/s) of a path that the explorer had planned again after an ultrasonic stop at the same post. While the post passed the robot's right side, at 0.04 m by the official score, no sensor cone covered it. The
post was on the map, and the robot's own believed position was already 0.13 m from it: a check of the body against the map would have stopped it.

### Cited Findings
Log times. Post: a cylinder of 0.03 m radius at (17.45, 1.08) in the true map — [q7_near.out](../../../../../validation_logs/20261225/loss_study/q7_near.out)

- **242.5 to 258.6 s:** exploring goal 86 at (18.1, 1.4), given at 240 s. At the end of this drive robot1 reversed at 0.17 m/s towards the post. 258.55 s: EMERGENCY_STOP "rear free 0.12 m <= stopping distance"; the post was in the cones `rear` and `rear_left`
  — [safety_events.jsonl](../../../../../validation_logs/20261225/sector_division/n7_ware_v2/safety_events.jsonl), [q7b_cones.out](../../../../../validation_logs/20261225/loss_study/q7b_cones.out)
- **263.5 s:** Nav2 "Failed to make progress", the explorer "goal 86: planned again from here" — [launch.log](../../../../../validation_logs/20261225/sector_division/n7_ware_v2/launch.log) lines 7926 to 7932
- **The new path:** two legs, 0.37 m forward and 1.33 m backward. The forward leg ended 20 degrees off its heading, the backward leg 18 degrees off —
  [exploration_robot1.json](../../../../../validation_logs/20261225/sector_division/n7_ware_v2/exploration_robot1.json). The explorer accepts up to 30 degrees and 0.30 m before the next leg (`MISFIT_DEG`, `MISFIT_M`) —
  [explorer.py](../../../../src/langrobot_mapscale/scripts/explorer.py)
- **268.0 to 273.0 s: the drive backward.** State DRIVE, sent through FollowPath (`drive_leg`, way -1). Not a creep (NUDGE), not a run-up, not `back_out`, not a gap look — [explorer_states.csv](../../../../../validation_logs/20261225/sector_division/n7_ware_v2/explorer_states.csv),
  [allocation.jsonl](../../../../../validation_logs/20261225/sector_division/n7_ware_v2/allocation.jsonl). The rear end turned 49 degrees while it reversed: heading -89 to -138, then back to -116 degrees —
  [q7_near.out](../../../../../validation_logs/20261225/loss_study/q7_near.out)
- **Ultrasonic safety:** 268.0 to 269.5 s the post was in `rear`, `rear_left`, `rear_right`, then `rear_outer_right` (last 0.09 m); status 1 = "something in range", no slowing, because it lay outside the corridor of the commanded curve. **From 269.8 to 271.2 s it was in no cone at all; the
  recorded status was 0 = CLEAR.** From 271.3 s in `front_right`, 0.12 m, going away — [q7b_cones.out](../../../../../validation_logs/20261225/loss_study/q7b_cones.out); rules in
  [ultrasonic_logic.py](../../../../src/langrobot_formation/langrobot_formation/ultrasonic_logic.py)
- **The map knew the post** at least from 240 s on: occupied cells at x 17.48 to 17.58, y 0.98 to 1.18, in the merged map (coverage_maps/000240.npz) and in robot1's own map (x 17.50 to 17.55, y 0.98 to 1.03 at 265 s). Position error at that moment: +0.03 m in x, -0.13 m in y
  — [q7_near.out](../../../../../validation_logs/20261225/loss_study/q7_near.out)
- **By its own belief** the middle of robot1 was 0.28 m from the mapped things at 269.8 s, 0.13 m at 270.5 to 270.8 s and 0.25 m at 271.5 s. A path must keep 0.28 m — [q7b_cones.out](../../../../../validation_logs/20261225/loss_study/q7b_cones.out)
- **The guard for driving backward did not act:** `Behind` looks at one point of the map 0.29 m behind the middle, not at the sides — [legs.py](../../../../src/langrobot_mapscale/langrobot_mapscale/legs.py)
- **Gap:** the official score says 0.039 m (`metrics.json`); `n7_ware_v2_check/near.out` says -0.005 m because it takes off half a map cell. No contact was counted

### Inferences
- The most likely chain: the backward leg began 20 degrees off the planned heading, so the car swung out of the planned corridor by about 0.15 m. The position error alone does not explain it, because the robot was too close by its own belief.
- Two small rules outside the protected files would each have caught it: (1) check the whole outline at the believed pose against the map while driving backward, not one point behind; (2) allow less than 30 degrees of error before a **backward** leg starts, else
  plan again. The blind sector beside the body is a limit of the sensor layout, not of the program.

### Gaps
- The recorded data hold only the length of the planned legs, not their points: how far the car left the planned path is inferred, not measured.
- The cones are computed from the sensor geometry in the code and the true pose; the raw range readings were not recorded.
- One event. It says nothing about the rate of such events.
