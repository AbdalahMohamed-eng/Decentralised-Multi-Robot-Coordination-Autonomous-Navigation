# LangRobot — performance audit

All numbers measured on this machine (8 threads, Intel Iris Xe), headless (`gui:=false rviz:=false`), seven
robots, formation demo, warehouse world, no robot commanded, 60 s window after the simulation has run 40 s
(`probe.py rtf` + `cpu_profile.py`, both in `langrobot_bringup/scripts/validation`). CPU % is of ONE core.
Evidence: `validation_logs/20261203/P1_rtf_default`, `P2_rtf_no_ultrasonic`, `P3_rtf_front_array`.

## 1. Where the time goes (before)

| Measurement | P1 full system | P2 ultrasonic off |
|---|---|---|
| Real-time factor (sim s / wall s) | **0.192** | **0.998** |
| Gazebo server CPU | 75 % | 110 % (doing 5× more simulated time) |
| Machine CPU used | 381 % of 800 % | 556 % |

The machine was not CPU-bound (≈ 50 % idle). Each simulated ultrasonic sensor is a `gpu_lidar`, i.e. a render
camera; 28 of them (4 per robot) made Gazebo render-bound on the integrated GPU. Every Python node is
far below one core; none limits the simulation.

## 2. Optimisation performed (simulation model only)

| Change | Why it is safe |
|---|---|
| Per robot, one 180° `front_array` beam (1° × 3 rows, same 0…+7.5° elevation) replaces the three 15° cone sensors; the three readings are derived from its hit points (as already done for the rear) | Same `sensor_msgs/Range` topics, rates (15 Hz), frames, geometry and supervisor; denser rays than before (1° vs 3.75°); `test_front_cones_from_the_front_array_see_what_the_cones_saw`; Gazebo obstacle bench repeated |
| `ultrasonic_sim_adapter` derives readings with numpy (`virtual_ranges`) | `test_vectorised_virtual_ranges_match_the_reference` (50 random scenes) |
| Front sensor boxes no longer drawn | the wide beam must not see its own robot (cosmetic) |

Not done, on purpose: lowering sensor or supervision rates, coarser beams, fewer robots.

## 3. Result

| Measurement | Before (P1) | After (P3) |
|---|---|---|
| Real-time factor | 0.192 | **0.268** (+40 %) |
| `ultrasonic_sim_adapter` CPU | 44.5 % | 31.4 % |
| Gazebo server CPU | 75 % | 84 % (more simulated time per second) |
| Render cameras | 29 | 15 |

Protection after the change (Gazebo obstacle bench, `B03_obstacles` vs `G8_obstacles`): all 7 front stops without
contact, clearances within ±2 cm of before; thin 3 cm post 9 cm off-centre 0.045 → 0.027 m (still no contact);
reverse suite `G8_reverse` PASS. See TEST_RESULTS.md.

## 4. Other measurements (after)

| Process | CPU | Note |
|---|---|---|
| `fleet_monitor` | 20 % | ~600 msg/s in Python (odometry, commands, statuses of 7 robots) |
| `teammate_scan_filter` | 20 % | per-beam Python loop over 360 beams × 6 followers at 10 Hz |
| `leader_state_publisher` | 19 % | Python TF listener on the shared `/tf` |
| each supervisor / follower controller | ~10 % / ~8 % | 20 Hz |
| memory | ~75 MB per Python node, Gazebo ~670 MB | |

Rates (simulation time, `G8_health`): leader state 20 Hz, follower states 6 × ~19 Hz, supervisor status 20 Hz,
final commands 20 Hz, ultrasonic 56 × ~15 Hz, LiDAR 10 Hz.

## 5. Not optimised, and why

* Python node CPU: no node limits the simulation; changes would add risk without a measured benefit.
* The remaining render cost (15 cameras + leader LiDAR) dominates; further gains need a dedicated GPU or a
  non-rendering range model (a new capability, next phase).
* Control performance (tracking errors) is reported per scenario in TEST_RESULTS.md, not changed here.
