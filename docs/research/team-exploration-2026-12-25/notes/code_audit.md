# Code audit of the seven-robot exploration and photo system (langrobot_mapscale)

## Which verified defects can harm safety or stop the mission?

### Takeaway
Three verified defects can leave a robot moving or a mission open without supervision: a FollowPath goal that is cancelled or stopped in the half second before Nav2 accepts it keeps driving, a robot whose transforms stop is still published as "fresh", and a robot that never gets a first scan keeps the mission open until the time limit. All three can be fixed in explorer.py, team_awareness.py and coordinator.py, outside the protected files.

### Cited Findings
Scope: read completely at commit 7c8f7d3 (last code commit 915afb9). Paths are relative to `../../../../src/langrobot_mapscale`. Recordings are GAZEBO-EXECUTED runs in `../../../../../validation_logs/2026122{4,5}/sector_division/`. "Snippet" and "fastsim" results are PLANNED (offline). The scratch scripts are in `/tmp/claude-1000/s/507729588559/scratchpad/audit/` (temporary folder, not in the repository); the recordings and the code were only read.

**S1. Orphaned drive goal.** Confidence: high for the mechanism, not observed in a recorded run.
- Code: `if self.goal_handle is not None and self.state in ('DRIVE', 'PLAN'): self.goal_handle.cancel_goal_async()`, then `self.assignment = self.goal = self.goal_handle = self.future = self.entry = None` [scripts/explorer.py:168-179]. The same condition is in `on_stop` [scripts/explorer.py:727-739]. `begin_drive` sets `self.goal_handle, self.future = None, self.nav.send_goal_async(goal)` [scripts/explorer.py:490], and the handle is only picked up in a later 0.5 s tick.
- Scenario: a cancel (lease, GONE, picture round over) or `/team/stop` arrives between sending and that tick. Nothing is cancelled and the future is dropped. Nav2 accepts and drives the whole path. After a cancel the route reservation is already released, so teammates may be granted the same corridor. After `/team/stop` `tick()` returns at once for ever [scripts/explorer.py:237-239].
- Verified: the real Explorer on the in-process fake bus, with a goal server that accepts late [scratch script t2_cancel.py]. Output: `cancel -> state IDLE | FollowPath goal cancelled: False | explorer still knows the goal: False`; `stop -> state DRIVE | FollowPath goal cancelled: False`.
- What still protects: the separation guard and the ultrasonic supervisor act on the velocity command, so this is a lost layer, not an unprotected drive.
- Smallest fix: keep every sent future; on cancel/stop with `goal_handle is None`, add a done-callback that cancels the handle as soon as it is accepted.

**S2. A pose that no longer changes looks fresh to everybody.** Confidence: high for the mechanism; no recorded run had it (pose age in tf_lag.csv of the four runs of 2026-12-25: median -0.1 s, largest 0.3 s).
- Code: `found = self.tf.lookup_transform(parent, child, rclpy.time.Time())` (= latest available) in a loop `for parent in ('map', f'{self.ns}/odom')` [scripts/team_awareness.py:78-92]. `tick` publishes whatever it found at 5 Hz [scripts/team_awareness.py:123-128]. The receivers time it by arrival: `self.rx[n] = t` with `t = self.now()` [scripts/separation_guard.py:53-58], `self.heard[...] = self.now()` [scripts/reservation.py:54-56], `self.health.on_heard(d['robot'], self.now())` [scripts/allocator.py:366].
- Verified with the real tf2 buffer (10 s cache), robot driving 0.4 m/s, SLAM correction 1.5 m, transform dies at 105 s [scratch script t4_tf.py]:

| What dies | 108 s, true x 4.7 | 112 s, true x 6.3 | 116 s, true x 7.9 | 130 s, true x 13.5 |
|---|---|---|---|---|
| SLAM (map->odom) | 3.5 (map) | 3.5 (map) | 6.4 (silently odometry) | 12.0 (odometry) |
| odometry | 3.5 (map) | 3.5 (map) | 2.0 (odometry, frozen) | 2.0 (frozen) |

- Wrong result: for up to 10 s the guard compares with a place the robot left (0.4 m/s x 10 s = 4 m); then the pose jumps to spawn + odometry without a word. `POSE_STALE_S` in the guard and `lost` in health never fire.
- Smallest fix, outside protected files: in team_awareness.tick do not publish when `now - found_at` is above about 1 s, and add `'source': 'map' | 'odom'` to the message. Silence is already handled by the guard ("it stands where it was last heard"), reservation and health.

**S3. No first scan: the robot "drives" for ever and the mission cannot complete.** Confidence: high.
- Code: `if want is None: return   # scan_limited and no scan yet` [scripts/explorer.py:333-334] comes before the 40 s limit of the creep. BOOT counts as driving [scripts/explorer.py:233], and `if any(robots_driving): self.streak = 0` [langrobot_mapscale/alloc.py:985]. `ready()` asks for map, pose and action servers, not for a scan [scripts/explorer.py:225-227].
- Verified: (a) the real Explorer without a scan: `after 900 s: state BOOT driving reported: True` [t13_noscan.py]; (b) a whole fastsim mission with robot4 without scan: see the table under the second question.
- Smallest fix: in step_creep, when `want is None and now - self.since > 40`, end the creep as TIMEOUT; and ask for a first scan in `ready()`.

**S4. One robot that is never ready blocks the start for ever.** `if len(ready) == len(self.names) or late` with `start_timeout_s` default 0.0 = off [scripts/coordinator.py:104-105, launch/mapscale.launch.py:909]; no eval script or `./langrobot` sets it (grep, no hit). Verified by reading; documented as an option, so this is a wrong default for real robots, not a coding error. Fix: a non-zero default (value to be chosen by the owner).

**S5. Messages wait in the queue when an allocator tick takes longer than its period.** Confidence: high for the mechanism; not a problem at the simulation speed used so far.
- rclpy yields the timer first and then ONE message per subscription per wait cycle [/opt/ros/humble/.../rclpy/executors.py, `_wait_for_ready_callbacks`]. The allocator runs in `rclpy.spin` with one thread [scripts/allocator.py:1526], a 1 s timer, and 35 poses/s from seven robots.
- Recorded working tick (wall ms, mean / p95 / max): n7_fast3 1652 / 3275 / 3873, n7_ware2 1342 / 2611 / 3847, n7_ware_v1 1190 / 2814 / 3569, n7_ware_v2 1341 / 2734 / 9054 [allocator.json]. These runs had a real-time factor of 0.13 to 0.14 [run.json], so 1.3 s wall was about 0.18 s of simulation.
- Isolated rclpy test, 35 messages/s, 1 s timer, 20 s [t10_exec.py]:

| Work per timer call | sent | handled | age of the last messages |
|---|---|---|---|
| 0.18 s | 698 | 692 | 0.0 s |
| 0.5 s | 710 | 692 | 0.0 s |
| 1.34 s | 732 | 48 | 2.9 s |

- On the same computer without Gazebo, ranking costs 140 to 330 ms per idle robot and the frontier extraction 27 to 69 ms on recorded maps of n7_ware_v2 [t12_prof.py]. With 1 or 2 idle robots a tick fits into 1 s; with seven idle robots it does not.
- Smallest fix: compute in a worker (or a second callback group with a MultiThreadedExecutor and a lock) and handle poses and results at once; until then stop ranking after a time budget per tick.

### Inferences
- S1 and S2 matter more in reality than in the simulation: action acceptance takes longer over Wi-Fi, and a SLAM node that dies is a normal event there.
- S2 also explains why a robot without a map was treated as healthy in n7_ware_v2 (next question).

### Gaps
- S1 was not looked for in the recorded Nav2 logs; no recorded run shows it for certain.
- The effect of S5 at real-time factor 1 with the real allocator was not measured, only with a stand-in node.

## What happens when one robot has no map, no transform, no planner, refuses every goal, or stops sending status?

### Takeaway
Only complete silence is handled well. A robot that answers but cannot work is never recognised: in n7_ware_v2 robot4 had no map, refused all 22 goals, took no photo, and the health monitor's counter never passed 3 of the 5 needed.

### Cited Findings
**F1. The health counter is reset by the robot's own creeping.** Confidence: high, shown by recorded data.
- Code: `if result == 'SUCCEEDED' or start is None or (xy is not None and math.dist(xy, start) > MOVED_M): n, start = 0, xy` [langrobot_mapscale/health.py:47-48], `FAILS_UNFIT = 5`, `MOVED_M = 0.3` [health.py:14-15]. The explorer creeps 0.5 to 3 m after one to three refusals [scripts/explorer.py:671-719]. `_way_changed` resets it too when a teammate nearby moves [health.py:37-39].
- Scenario (GAZEBO-EXECUTED n7_ware_v2): robot4 has no map (maps.npz holds merged and robots 1, 2, 3, 5, 6, 7), got 17 frontier, 3 photo and 2 make-way goals, all `REJECTED "no Nav2 path"`, drove 22.4 m of creeps and saved 0 photos (the others 26 to 43).
- Verified: its recorded results and positions replayed through the real TeamHealth: `results 22 largest count 3 limit 5 unfit ever: False` [t1_health.py].
- `forgive` clears both black-lists after the same 0.3 m [scripts/allocator.py:1094-1103], so the same frontiers are offered again.
- Smallest fix: a second counter in TeamHealth, "goals in a row refused without one accepted plan", that moving does not reset; 5 of them = unfit.

**F2. Nobody checks that a robot has its own map.** `ready()` uses the merged map and any pose [explorer.py:225-227]; the pose silently falls back to spawn + odometry [team_awareness.py:78-92]. Fix: ready only when the pose source is 'map' (needs the `source` field of S2); the allocator treats 'odom' as unavailable.

**F3. The broken robot uses up the team's tries.** Confidence: high.
- Photo places: `tries[key] = tries.get(key, 0) + 1` for every robot together; only BLOCKED/DECLINED give 0.5 back [allocator.py:1288-1290, 419-420]. Two refusals by one broken robot remove a place for all (VIEW_TRIES = 2).
- Frontiers: `SPENT_WEIGHT = {..., 'BLOCKED': 0.5, 'REJECTED': 0.5, 'ABORTED': 0.5}` [alloc.py:46] is team-wide: four refusals, or two at a narrow aisle or after the picture round (limit 1.0, allocator.py:531), give a small frontier up that nobody has looked at.
- Recorded: after robot4's refusals a teammate got the same frontier 8 to 115 s later (12 of 17 goals), or not at all (5 of 17; it may have been seen from elsewhere) [replay of allocation.jsonl, goals within 1.5 m].
- Fix: count a refusal only for the robot that refused; count for the team only when two different robots refused, or when the place was reached.

**F4. Alive pose, dead explorer.** `on_heard` is called for the pose OR the status [allocator.py:366, 371]. TeamHealth with poses only for 1200 s: `states ever reported {None}` [t11_lease.py]. The claim is held LEASE_S = 180 s, and its expiry does not tell health [allocator.py:613-624]. If the last status was IDLE the robot is given goals again and again, each blocking 3 m for 180 s. Fix: separate times for pose and status; an expired lease counts as a failed goal.

**F5. Offline missions with one broken robot** (fastsim, real nodes, depot, formation v, camera sees 4 m; robot4 broken) [t7_faults.py]:

| robot4 | result | time | coverage | photos | outline on 1 photo | floor driven by two | robot4's refused goals | health said |
|---|---|---|---|---|---|---|---|---|
| healthy | COMPLETED | 399 s | 99.6 % | 184 | 94.9 % | 20.5 % | - | - |
| planner refuses everything | COMPLETED | 440 s | 99.6 % | 165 | 92.8 % | 24.2 % | 24 (16 frontier, 7 photo, 1 make-way), until 401 s | never anything |
| the same, with the counter proposed in F1 | COMPLETED | 399 s | 99.6 % | 158 | 91.4 % | 17.7 % | 5, the last at 78.5 s | unfit at 79 s |
| no scan from the start (S3) | TIME_LIMIT | 1201 s; last goal given at 380 s, picture round over at 397 s | 99.8 % | 160 | 92.8 % | 15.8 % | - (BOOT all the time) | never anything |
| explorer hangs at 120 s, pose goes on (F4) | COMPLETED | 365 s | 99.5 % | 164 | 93.5 % | 21.7 % | one lease expired after 180 s | never anything |

One run each. The simulator is deterministic and `--seed` changes nothing without `--refuse` or `--pose-error` (seed 2 of the healthy case was identical), so these runs show WHAT happens, not a statistical time difference. In the hang case the last reported state was not IDLE, so the robot got no further goals; the repeated-lease case of F4 follows from the code and was not run.

**Handled well (no defect found):** a completely silent robot (status and pose stop) is `lost` after 8 s: its claim, reservation and place in the completion rule are released [health.py; coordinator.py:128-129; reservation.py:80-90]; recorded runs n7_fail_f1 and f2 of 2026-12-22 each show one `robot_lost` event.

### Inferences
- With F1, F2 and S2 fixed, robot4 of n7_ware_v2 would have been set aside after about 70 s (first goal at 37 s, 5th refusal at 107 s) instead of being used for the whole mission. Each of its 22 goals held a frontier or a photo place for about 5 s.

### Gaps
- Why robot4 had no map in n7_ware_v2 (SLAM start, scan, or transform) is outside this audit.
- One run per fault is not enough for a time claim: earlier work found a chance spread of 10 to 60 s between equal missions.

## Starvation and ordering: who is asked, and which counters or timers never reset?

### Takeaway
Two orderings are wrong with recorded effect: dispatch_gaps asks the same robot every tick until it succeeds, and a robot inside a narrow aisle can be locked out for 45 s by a teammate's frontier claim. A third, the end of the picture round, is decided while robots still explore and can never be taken back.

### Cited Findings
**O1. dispatch_gaps asks one robot for ever.** Confidence: high (known case).
- Code: `for robot in sorted(idle, key=lambda r: -self.view_wait.get(r, 0)): if not gaps or asked >= GAP_PER_TICK: break ... asked += 1` [allocator.py:559-564]. `GAP_PER_TICK = 1`; `asked` rises before any success, and `view_wait` is not reset. It is only reset in dispatch_views [allocator.py:1271], and only while offers exist.
- Recorded: first gap looks in n7_ware_v2 at 392 and 394 s, the round ended at 395 s. Replay of an earlier check on the recorded maps from 345 s [validation_logs/20261225/n7_ware_v2_check/hog.out]: as it is, robot1 is asked 29 times, robots 2, 4, 5, 7 never, 2 looks; with "asked without result goes to the back", 4 looks, the first at 347 s.
- Smallest fix: `self.view_wait[robot] = 0` when nothing was found, or count only grants in `asked` and stop on a time budget.

**O2. A robot in a narrow aisle has no claim between two goals.** Confidence: high.
- Code: `claim = self.registry.grant(robot, goal[:2], goal, now, radius=alloc.TRANSIT_RADIUS)`; if None `# somebody stands or drives there: again in the next tick` [allocator.py:1224-1226], up to `PASS_HOLD_S = 45.0`. But `owner_near` tests the OTHER claim's radius (3 m) round its frontier centroid as well [alloc.py:86-96], so "somebody drives there" is not what is tested.
- Recorded (n7_ware_v2): robot5's aisle goal was refused by the planner at 301.5 s. It stood at (11.41, -1.89). robot3 had got a frontier at (10.5, -2.4) at 299 s, 1.0 m from robot5, with its goal at (9.0, -1.9), 2.4 m away. robot3 held it until 346.5 s; `aisle_end ... held` came at 347.0 s. 46 refused grants, 45 s of one robot, and the aisle was given up for everybody (`held` counts as PASS_TRIES) [t9b_aisle.py, allocator.json].
- Why the frontier was given at all: the filter `driven` removes only frontiers of which 90 % of the cells lie in the aisle [allocator.py:665, alloc.py:574-577].
- Smallest fix: for a robot in `self.passing` test only the other robots' goals with 1.2 m (robot3's goal was 2.7 m from robot5's last goal, so it would have been granted); and do not offer frontiers within the claim radius of a robot in an aisle.

**O3. The picture round is ended during the exploration.** Confidence: high.
- Code: `self.view_report(bool(grants), now)` [allocator.py:775]; `if exploring: self.view_since = None / elif self.view_since is None: self.view_since = now` [allocator.py:1307-1310]; `now - max(self.view_since, self.view_gained) > self.view_slow and not self.passing -> 'too slow'` [allocator.py:1323-1324], VIEW_SLOW_S = 30. "Exploring" is true only in a tick that GIVES a frontier. Running frontier drives and gap looks do not count, and `view_over` is never reset.
- Recorded [t4_round.py]: n7_fast2: over at 524 s while robot6 was on a frontier goal (477 to 532.5 s); then 6 more frontier goals (533 to 655 s) and 231 s until the end of the log (755 s) without any planned photo; last photo at 532.8 s. n7_ware_v2: over at 395 s while both gap looks were running (to 400.2 s), so the gaps behind them were closed [open_gaps returns nothing, allocator.py:539-540].
- Smallest fix: `exploring = bool(grants) or any claim that is not a view / make-way / nudge claim`; and clear `view_over` when frontiers are given again.

**O4. Smaller ones.**
- `waits_for`: a robot blocked by a parked teammate gets no other goal until the teammate's make-way move has ended [allocator.py:1022, 1031-1032]. Verified by reading.
- A photo place is left to a "nearer" teammate for up to VIEW_LEAVE_S = 10 s, also when that teammate is still driving elsewhere or is the broken one [allocator.py:1184-1192, alloc.py:656-661]. Skipped are only robots in an aisle and unavailable ones.
- `call_off` runs only in a tick with an idle robot (`if not idle: ... return` at allocator.py:653-655 stands before `self.call_off(fm)` at 658). See the next question for its effect.
- Fallback division: `check_team` sets `division_frozen = True` but not `cooperative` [allocator.py:331], and `on_division` then returns early, so a camera team stays in the regional mode that was switched off for cameras [allocator.py:899-910]. Only when the leader is lost at the start. Verified by reading.

### Inferences
- O1, O2 and O3 came together in the last 100 s of n7_ware_v2: the aisle was given up at 347 s, the gaps were first looked at at 392 s, and the round was closed at 395 s.

### Gaps
- How much floor or how many photos O2 cost in total was not measured.

## Is the assignment greedy, and does it look ahead?

### Takeaway
It is a greedy choice of the cheapest (robot, frontier) pair over the robots that are idle in this tick, not in list order. Because 65 to 77 % of the frontier goals were given with exactly one idle robot, it works as "first come, first served", without looking at robots that will be free soon and without ever exchanging goals.

### Cited Findings
- `pairs = sorted((c, r, i, goal) for r, d in cands.items() ...)`, "Cheapest pair first" [alloc.py:924-942]. Ties are broken by robot name, so it is deterministic.
- `idle` = status IDLE, no claim, pose known, available [allocator.py:643-644]. Goals of driving robots are used only as forbidden zones (3 m), not as future free robots.
- Idle robots at a grant [t9_idle.py]: n7_fast1 60 of 93 with one, n7_fast2 74 of 107, n7_fast3 75 of 98, n7_ware2 46 of 64, n7_ware_v1 49 of 65, n7_ware_v2 57 of 83.
- Upper limit of what looking ahead could bring [t9_idle.py, straight lines]: grants for which a teammate that was free, or free within 15 s, stood more than 3 m nearer:

| Run | grants | with a nearer teammate | way saved at most |
|---|---|---|---|
| n7_fast1 | 93 | 12 | 88 of 380 m |
| n7_fast2 | 107 | 4 | 35 of 456 m |
| n7_fast3 | 98 | 11 | 92 of 415 m |
| n7_ware2 | 64 | 6 | 43 of 271 m |
| n7_ware_v1 | 65 | 8 | 57 of 272 m |
| n7_ware_v2 | 83 | 12 | 86 of 382 m |

- Cancelling: only `call_off` does it (3 ticks without ANY frontier of 2 m2 or more within GONE_RADIUS_M = 6 m) [allocator.py:1359-1383]. `there` also contains frontiers that were given up, because it uses `fm.gain_m2` and not `work_gains` [allocator.py:1367]. `release_stale_claims` exists and was off in all four runs of 2026-12-25 [allocator.json params].
- What that costs is small [t10_calloff.py, recorded maps every 5 s]: 0 to 5 goals per run went on for 5 s or more after their frontier had vanished; 0 to 110 robot-seconds of 986 to 1510.
- The photo choice (alloc.view_goal) does look ahead: it counts a driving teammate's way over its goal [alloc.py:656-661].

**Frontiers that are given up although much is behind them.** Confidence: high for the mechanism, medium for the cost.
- The memory "given up" is a 0.75 m cell of the centroid [alloc.py:58-60; langrobot_formation ExplorationSupervisor], without the size. Snippet: a gap of 0.8 m visited twice, then an opening of 6 m with the same middle and 39 m2 behind it: `offered: [0]`, the big one is not offered [t3_key.py]. Recorded: n7_fast3 key (8, 26), closed after 2 visits at 315 s, was 7.5 m long with 14 m2 from 320 to 350 s; n7_fast2 key (5, 27), 2.6 m, 26 m2, from 300 to 430 s [t3b.py].
- The comment says "longer frontiers are never given up" [alloc.py:43], but the aisle rule closes them "however long" [allocator.py:526-534]. Recorded: 18 frontiers of 1.3 to 5.2 m with 5 to 52 m2 of expected unknown floor were closed that way (n7_fast3 5, n7_ware2 2, n7_ware_v1 4, n7_ware_v2 7) [t3d.py]. An aisle with an unknown end is taken 6 m longer [alloc.py:568], which can reach into open floor.
- Fix: key + size: a frontier that has grown by more than about 1 m since it was given up is open again; close by the aisle rule only what is at most as wide as the aisle.

### Inferences
- A look-ahead assignment (count robots that will be free within about 15 s, as view_limits does for photos) could save at most 8 to 23 % of the straight-line way to frontiers. The real gain is lower, because the calculation ignores what the other robot would have done instead.

### Gaps
- No replay of a whole mission with another assignment was made; the table above is an upper limit from single decisions.

## Which waits and timers cost time, per goal and in total?

### Takeaway
Each goal costs about 6.5 s of standing before the wheels turn (3.0 s settling, 1.9 to 2.2 s until the next goal arrives, 1.0 s planning, 0.5 s reservation), and robots drive only 40 to 48 % of the mission. The largest block is idle time after the last frontier was given, 300 to 657 robot-seconds per run on 2026-12-25.

### Cited Findings
Robot-seconds per state, GAZEBO-EXECUTED runs [explorer_states.csv]:

| Run | DRIVE | IDLE | SETTLE | BOOT | PLAN | REPLAN_WAIT | RESERVE | NUDGE |
|---|---|---|---|---|---|---|---|---|
| n7_fast3 (3955) | 48 % | 23 % | 10 % | 8 % | 5 % | 4 % | 2 % | 0 % |
| n7_ware2 (2751) | 46 % | 25 % | 11 % | 7 % | 5 % | 4 % | 2 % | 0 % |
| n7_ware_v1 (2912) | 46 % | 23 % | 10 % | 5 % | 6 % | 5 % | 3 % | 1 % |
| n7_ware_v2 (2814) | 40 % | 25 % | 11 % | 6 % | 6 % | 4 % | 2 % | 6 % |

Undisturbed cycle from the end of one drive to the start of the next, mean of 52 to 91 cycles per run [t6_goal.py]:

| Run | SETTLE | IDLE | PLAN | RESERVE | sum |
|---|---|---|---|---|---|
| n7_fast3 | 3.04 | 1.92 | 1.0 | 0.5 | 6.46 s |
| n7_ware2 | 3.02 | 2.17 | 1.0 | 0.5 | 6.69 s |
| n7_ware_v1 | 3.01 | 2.16 | 1.0 | 0.5 | 6.67 s |
| n7_ware_v2 | 3.04 | 1.85 | 1.0 | 0.5 | 6.38 s |

Where it comes from in the code:
- SETTLE 3.0 s: `settle_time` default 3.0 [explorer.py:73, 245]; not a launch argument.
- IDLE about 2 s: the state is reported BEFORE it is changed in the same tick (`self.report()` at explorer.py:240, change at 246), so "IDLE" goes out 0.5 s late; the allocator looks once per second; the answer is taken up in the next 0.5 s tick.
- PLAN is exactly 1.0 s because the two answers of the planner action are polled in two 0.5 s ticks [explorer.py:415-425], however fast the planner is. RESERVE is one more tick [explorer.py:498-507].
- Smallest fix without touching a safety value: act on answers in done-callbacks and publish the status at every state change. That removes about 0.5 (status) + about 1 (plan) + about 0.5 (reserve) s of the 6.5 s. Whether 3 s of settling are needed is a measurement, not a code question.

Refused and blocked goals:
- A refusal takes 5.0 to 5.3 s: plan 1 to 1.5 s, REPLAN_WAIT `RELAX_WAIT_S = 2.5` s for a second plan with smaller teammate discs [explorer.py:51, 458-468], second plan 1 s. It is NOT a 5 s planner time-out. The second plan is made also when the reason has nothing to do with teammates.
- Time held by failed goals per run: n7_fast3 155 s (17 goals), n7_ware2 235 s (14), n7_ware_v1 219 s (17), n7_ware_v2 189 s (32) [allocation.jsonl, held_s of REJECTED, BLOCKED, ABORTED].

Idle spells longer than 3 s, before / after the last frontier goal [t5b.py]: n7_fast1 127 / 485, n7_fast2 1090 / 564, n7_fast3 34 / 657, n7_ware2 76 / 407, n7_ware_v1 157 / 337, n7_ware_v2 237 / 300 robot-seconds. From the last frontier goal to the end of the log: n7_fast3 235 s, n7_ware2 116 s, n7_ware_v1 88 s, n7_ware_v2 79 s.

Other fixed waits: no route answer 6 s; denied route 4 s before the next plan [explorer.py:50]; REST_TICKS 2; VIEW_IDLE_TICKS 2; VIEW_LEAVE_S 10; VIEW_STUCK_S 15; VIEW_REST_S 5; PASS_HOLD_S 45; LEASE_S 180 [allocator.py:69-113, alloc.py:23].

### Inferences
- With 83 to 122 drive-to-drive gaps per run, 2 s less per goal is about 170 to 240 robot-seconds per mission, 25 to 35 s of mission time if it were spread evenly over seven robots. That is an estimate, not a measurement.
- The photo round after the exploration is the largest single block: most robots stand while few drive. Photographing more on the way, or giving photo goals during the exploration, attacks this block; tuning tick times does not.

### Gaps
- How long slam_toolbox really needs to settle was not measured here.
- fastsim cannot show the gain of faster ticks: its nodes take no computing time.

## Photos: is the choice optimal, are pieces photographed twice, are there races between robots?

### Takeaway
The recorder itself has no double-photo race in the simulation, and almost every photo trip that arrived brought at least one new photo. The waste is in the planning: two robots are regularly sent to the same piece at the same time, a granted place is never checked again, and the greedy list is built with one measure and used with another.

### Cited Findings
**P1. Two robots for the same piece.** Confidence: high.
- Code: the claim is made for `goal[:2]` with 1.2 m [allocator.py:1281]; the piece itself, `offer['at']`, goes only into the message [allocator.py:1292]. The planner does not listen to `/team/assign` (its subscriptions: map, pictures, pose [scripts/view_planner.py:47-49]), so it offers the same facets again from another place 3 s later.
- Recorded pairs of photo goals running at the same time whose pieces lie less than 2 m apart [t5_views.py]: n7_fast1 6, n7_fast2 2, n7_fast3 6, n7_ware2 2, n7_ware_v1 3, n7_ware_v2 2, of 18 to 36 photo goals per run. Closest: 0.1 m (n7_fast3, robot4 at 371 s and robot2 at 401 s).
- Smallest fix: the allocator drops offers whose `at` lies within about 1.5 m of the `at` of a running photo goal and that look from a similar side; better: the view planner subscribes to the granted places and counts their facets as taken.

**P2. A photo goal is never checked again.** `call_off` keeps every claim in `view_ids` until the round is over [allocator.py:1366-1376]. A place that a teammate photographs in passing is still driven to. Its cost: arrivals without any new photo on the whole trip were rare, 0 or 1 per run (16 to 44 robot-seconds) [t5b.py]. But 1 to 13 arrivals per run brought no photo at the goal itself, only on the way (n7_ware_v1 13 of 27) [t5_views.py]. For those the last part of the trip was not needed.
- Fix: in every plan the view planner reports the remaining gain of the running goals; the allocator cancels when it falls below the limit for giving one.

**P3. The greedy choice.** views.plan takes the place with the largest gain first, each next one counted without what the former ones add, at least AWAY_M apart [views.py:426-500, gain.argmax at 487]. The allocator then takes gain / (way + 4 m) in another order [alloc.py:698-724]. So a place can look worthless because a better place far away, which nobody may ever visit, has taken its facets. Greedy set cover is a good approximation for the number of places, but this list is not used in greedy order, so that quality does not carry over. Verified by reading.
- Fix: offer places without subtracting (or subtract only what is really granted) and let the allocator do the subtraction when it grants.

**P4. Progress is measured against a maximum that can fall.** `v['ready'] >= self.view_mark[0] + max(1, 0.01 * v['possible'])` [allocator.py:1305-1306]; `ready` fell in 9 to 18 of the plans per run, by up to 12 facets, when the map changed [views.json]. 1 % is 10 to 16 facets, so one fall can hide real progress for the 30 s rule. Confidence: medium. Fix: compare with the value 30 s ago.

**P5. Minor.** `view_key` rounds 15 degree headings to 30 degrees with Python's round-half-to-even: 45, 60 and 75 degrees share one key, 30 is alone [allocator.py:1163-1165; t3_viewkey.py]. Tries of one direction count for its neighbours. Fix: use the heading step itself.

**Turned out fine.**
- Double photos through the delay recorder -> planner: one recorder node serves all robots and updates `Wanted` at once; a waiting picture is checked again before it is saved [views.py BestView.offer, "a teammate photographed it, or the map changed"].
- Real robots with one recorder each: every recorder listens to `/team/pictures` of the others [picture_recorder.py:87, 120-123]. What is left is the time a message needs plus the up to 2 s that a chosen picture waits: two robots can then save the same piece once. Not measured.
- A robot without a map saves nothing (`no_position`), it does not save pictures at wrong places [picture_recorder.py:192-200; robot4 in n7_ware_v2: 0 photos].

### Inferences
- Of 198 to 499 photos per run, 79 to 100 % were taken before the last frontier goal was given (n7_ware_v2 184 of 198, n7_fast3 393 of 499). The number of photos is therefore decided by the rule in the recorder, and the time by the photo round.

### Gaps
- How many photos an optimal set would need on the recorded maps was not computed here.

## Units, frames, stale data, swallowed exceptions, races, growth, blocking calls

### Takeaway
No wrong unit or frame and no off-by-one with an effect was found. The real problems of this group are the stale pose (S2), the lost action future (S1) and the long allocator tick (S5); the rest is minor or was checked and is fine.

### Cited Findings
Minor defects (all verified by reading only):
- Every planner failure is called "no Nav2 path" [explorer.py:428-432], also a missing transform or an aborted server. That is why robot4 looked like a robot in a bad place. Fix: put the action status into the reason.
- A route answer is matched by the goal's id only [explorer.py:493-496]. After "no reply" and a new request for the same goal, a late answer to the old path can be taken for the new one. Needs an answer later than 6 s; confidence low that it ever happens. Fix outside the protected file: a new id per request.
- Expired or lost gap looks stay in `gap_ids` and do not count in `looked_into` [allocator.py:613-624]. A tiny leak and one look too many.
- merger: the map is built anew each second from the LAST map of every robot [scripts/merger.py:211-216], also of a lost robot or one that has drifted; there is no way to leave one out.
- team_awareness works on whole grids in the thread that also publishes the pose at 5 Hz [scripts/team_awareness.py:107-121].
- allocator.py writes allocator.json inside every working tick [allocator.py:808, 1510-1520]. Not measured as a problem.

Checked and fine:
- A cancel that crosses a new goal: ids differ, the explorer ignores it.
- A goal for a robot that is no longer idle: it answers DECLINED; 0 cases in the logs.
- Order of ties in `assign`: sorted, deterministic.
- Memory: the lists (shots, tries, driven squares) grow by hundreds of entries per mission.
- A robot that got a gap look or photo goal is not given a frontier in the same tick.

**What fastsim does not model** [eval/fastsim.py]: computing time of the nodes, message delay and loss, SLAM failure and drift (only a constant offset), the real planner's refusals and time, turning in arcs (robots turn on the spot), the real supervisor, picture and transform delay. So S1, S2, S5 and F2 cannot show up there.

### Inferences
- An offline pass is no evidence for anything that depends on delay or on a broken map; those need tests like t2_cancel.py and t4_tf.py.

### Gaps
- sector_division.py, division_leader.py, bands.py and sectors.py were not audited line by line; they matter only for strategies not in use, and for make-way targets.

## Architecture: what is mixed, dead, duplicated or hard-coded, and what is a low-risk split?

### Takeaway
allocator.py (1532 lines) holds failure handling, eight kinds of goals, the end of the mission, markers and statistics in one class. The kinds of goals differ only in a few properties, so one small "goal kind" table can replace the separate id dictionaries, and most of the defects above sit exactly where a kind was forgotten in one of the lists.

### Cited Findings
- Kinds with their own id set or dictionary: convoy, visit, make_way, measure, nudge, view, gap, plus plain frontiers. The tuple `special` is written out twice and differs: `gap_ids` is missing in call_off [allocator.py:1366] and present in nobody_explores [allocator.py:1392]. It may be intended (a gap look may then be called off when its gap has gone), but nothing says so. The expiry branch lists convoy, make-way, measure, visit, nudge and view, not gap [allocator.py:613-624].
- The block "grant, remember id, build message, publish, note" is repeated; `assign_pub.publish` occurs 16 times in allocator.py.
- Not used with `sector_division` + forward cameras: bands / convoy (63 lines mention them), sectors and sector_bias, the measuring runs, visits, region switching, view_near (VIEW_NEAR_M = 0).
- About 45 module constants with an effect on behaviour are not parameters [allocator.py:40-115, alloc.py:19-46, 271, 535-543]; many are marked PROVISIONAL.

### Inferences
Proposed order, each step small and testable alone, behaviour unchanged except where a defect is named:
1. `goals.py` (pure): `Kind(name, radius, exclusive, counts_for_health, blacklists, cancel_when)` and one `issue(robot, kind, goal, ...)`. Replaces the id dictionaries; fixes the missing gap entries.
2. `team_state.py` (pure): poses with age and source, status, health (F1, F2, F4, S2).
3. `photo_round.py` (pure): offers, tries, running pieces, end rule (O3, P1, P2, P4).
4. `aisles.py`: AislePass, `passing`, `passed`, dispatch_pass (O2).
5. `strategies/`: bands, sectors and bias, measuring, visits; loaded only when chosen.
6. The node: subscriptions, one dispatcher "ask the kinds in order, every idle robot, within a time budget" (O1, S5), markers and report writer.
Fix the defects first, one commit and one regression test each, then split; the split alone brings no time and no floor.

### Gaps
- No effort estimate was made, and no part of the split was tried.
