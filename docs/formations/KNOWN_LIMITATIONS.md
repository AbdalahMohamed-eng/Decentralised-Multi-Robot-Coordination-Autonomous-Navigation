# Formation system: frozen state and known limitations (2026-12-16)

The universal formation system is **frozen** for the collaborative-mapping research: no new formations, controller or
planner changes. The mapping study uses only the two drivable formations, `column` and `two_teams`.

Sources: `FORMATION_RESULTS.md` §6, `../validation/TIER2_ENGINEERING_REVIEW.md`,
`../validation/FORMATION_PROGRAMME_CLOSURE.md`. All evidence is Gazebo simulation, not physical validation.

| ID | Limitation | State |
|---|---|---|
| A-02 | column -> two_teams refused (planner start-obstacle model vs real column spacing) | open |
| A-03 | column -> diamond refused (same mechanism) | open |
| C-04 | double_column -> column: preview accepted, execute refused (2 cm positioning noise) | open |
| A-04 | executed outline gap 0.177 m against a planned >= 0.20 m (hard limit 0.10 m) | open |
| - | `two_teams` never executed normally in Gazebo | open; matters for the sub-team strategy of the mapping study |
| - | `diamond`, `v`: recovery-only execution evidence | open; not used by the mapping study |
| - | wide formations are static only (cannot drive) | by design |
| - | a failed recovery can leave the swarm frozen with no software way out | open |
| B-27 | start-up race: controller spawner gives up, run invalid and rerun | open; see note |
| B-29 | formation corridor check: only option (a) implemented | deferred by the owner |

**B-27 note (2026-12-16).** A system `apt upgrade` on 2026-12-16 01:45 updated the ROS 2 Humble packages (Fast DDS,
rclcpp, ros2_control, gz_ros2_control, SLAM Toolbox among them). In the first start-ups afterwards B-27 occurred 3 times
in about 14 launches, against 3-4 in roughly 100-120 runs in December. The sample is too small to say the update is the
cause. Results from before and after the update come from different software and must be labelled as such.
