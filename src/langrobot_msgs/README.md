# langrobot_msgs

Messages and services of the leader-follower and formation system. Every field is explained in the files.

| Message | Topic | From |
|---|---|---|
| `LeaderState`, `LeaderTrajectory` | `/langrobot/leader_state`, `/langrobot/leader_trajectory` | leader |
| `FollowerState` | `/langrobot/follower_states` | every follower |
| `SafetyStatus` | `/<robot>/safety_status` | ultrasonic safety |
| `FormationPlan`, `FormationStatus`, `FormationAssignment` | `/langrobot/formation_*` | mission, formation manager |

Services: `ConfigureFormation` (any catalogue shape, preview or execute), `SetFormation` (by number).
The exploration package uses JSON in `std_msgs/String` on `/team/*` instead.
