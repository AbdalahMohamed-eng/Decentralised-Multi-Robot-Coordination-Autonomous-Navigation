# LangRobot — baseline results (before the safety fixes)

Date: 2026-12-03. Branch `feature/langrobot-formation` with the owner's uncommitted work (source snapshot:
`~/ackermann_ws/validation_logs/20261203/source_snapshot_pre_fixes.tar.gz`, `git_status_pre_fixes.txt`).
**Gazebo Fortress simulation only. Nothing here is evidence of physical safety.**

Machine: Ubuntu 22.04, ROS 2 Humble, 8 threads, 15 GiB. Headless runs, real-time factor about 0.33 with
the probe attached. Each run is one isolated simulation (`sim_run.sh`: private network namespace,
`ROS_DOMAIN_ID=42`, `rmw_fastrtps_cpp`). World: `warehouse.sdf` unless stated; column formation,
0.8 m spacing, `follower_localization:=external` (simulated positioning with random noise, **not
seeded**, so repeated runs differ slightly).

Raw logs: `~/ackermann_ws/validation_logs/20261203/<run>/` (launch.log, probe.log, ROS logs).
Results (JSON): `docs/validation/evidence/baseline/`.

## Build, unit tests, static checks

| ID | Test | Result | Evidence |
|---|---|---|---|
| B-BUILD | `colcon build --symlink-install`, 49 packages, 18 min 14 s wall | PASS (stderr output only from `sllidar_ros2`) | `01_build.log` |
| B-UNIT | 89 tests (81 existing + 8 for the unwired election prototype), 90.6 s | PASS | `02_unit_tests_baseline.log` |
| B-PY | AST parse of all Python files, YAML load | PASS | console |

pytest needs `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` on this machine (a ROS launch_testing plugin fails to load).

## Simulation scenarios

| ID (run) | Configuration | Expected | Actual | Verdict | Limitations |
|---|---|---|---|---|---|
| B01 health | formation, preassembled | all topics, TF, 21 sensors, one final publisher | one TF root `map`, 119 frames, no multi-parent frames; 21/21 sensors ~15 Hz; supervisor is sole publisher of every `cmd_vel_stamped`; spawn spacing 0.800 m | PASS | follower models keep unused LiDAR/camera links |
| B02 screenshots | GUI / RViz | 7 robots visible | Gazebo shows the column, RViz Global Status OK with 7 robot models | PASS | labels overlap at overview zoom; XWayland needs `xwd` capture |
| B03 front obstacle ×7 | flat world, 2.0 m spacing, follower controllers killed, 0.35 m/s | stop without contact | all 7 stopped, 0.10–0.16 m clearance, 0.003–0.024 m travel after the stop decision | PASS | box obstacles only |
| B03 side / arc / multiple / thin / narrow / person / trapped | same | stop when in path, pass otherwise | as expected; 0.55 m passage passed, 0.24 m refused | PASS | |
| B03 oncoming moving box | box teleported toward a robot at 0.3 m/s | robot stops | robot stopped; the box then moved into the stationary robot | LIMITATION | no evasive motion exists |
| B03 reverse into obstacle | follower_6, -0.2 m/s | no collision | **collision** (`reverse command not monitored`) | **FAIL** | no rear sensors |
| B04 nominal source silent | kill command source | stop | standstill 0.34 s | PASS | |
| B04 supervisor crash / hang | SIGKILL / SIGSTOP | stop | 0.61 s / 0.53 s (controller reference timeout) | PASS | relies on the simulated controller watchdog |
| B04 all ultrasonics lost | kill adapter | stop | 0.41 s, SENSOR_FAILURE | PASS | |
| B05 navigation baseline | goal (4,0) | arrive, column holds | 0.161 m goal error, spacing 0.72–0.81 m, no collision | PASS | one goal |
| S01 robot 3 blocked | box ahead of follower_2 | robot stops, swarm reacts, rejoin | stopped in 0.13 s, no contact; **leader drove on 5.0 m**; rejoined after removal | **FAIL** (no swarm reaction) | |
| S02 robot 4 motor failure | controller deactivated | detect, hold | **not detected; leader drove on 5.1 m**; followers behind stopped on gap | **FAIL** | |
| Follower computer lost | SIGSTOP of its supervisor + controller | detect, hold, SLAM unaffected | column stopped within 2.4 s; **filtered scan to SLAM 10 Hz → 0 Hz** | **FAIL** | SIGSTOP may also stall DDS shared-memory writers, so the stop cannot be credited to the design |
| S07 two followers lost | same, two robots | detect, hold | stopped within 2.4 s; no fault reported | **FAIL** (no detection) | same caveat |
| S03 leader computer lost | SIGSTOP all leader processes | followers stop | all stopped within 0.96 s, followers COMM_LOST; no replacement | PARTIAL | |
| Leader data muted 8 s (rerun B06) | `publish_enabled=false` | all stop | followers stopped (detected 0.57 s); **leader drove on 2.9 m alone**; column rejoined after restore | **FAIL** (leader unaware) | first run B05 was INCONCLUSIVE: the harness failed to mute |
| S04 leader LiDAR lost | bridge restarted without `/leader/scan`, box ahead | stop | leader stopped in 1.2 s, no contact | INCONCLUSIVE | restarting the bridge also interrupts `/clock`; no LiDAR monitor exists in the code |
| S05 follower localisation lost | positioning restarted without follower_3 | stop, report | follower stopped and went **silent**; column stopped within 3.3 s | PARTIAL | not distinguishable from a dead robot |
| Localisation jump 0.6 m (rerun B06) | one follower | reject | follower_3 went silent and did not move; leader drove 3.8 m | PARTIAL | B05 run INCONCLUSIVE (harness killed all positioning); the jump itself was not shown to be rejected |
| S14 follower controller restart | kill, restart, then duplicate | rejoin only after verification; reject duplicate | **restarted controller drove 2.9 m without any check; duplicate not detected** | **FAIL** | |
| S06 coordinator failure, S08 all Wi-Fi, S12/S13 E-stop | — | — | no software E-stop, heartbeat or fleet monitor exists | **FAIL (not implemented)** | |
| S09 low battery | — | — | no battery interface | NOT TESTED (not implemented) | |
| Physical hardware | — | — | none available | NOT TESTED | |
