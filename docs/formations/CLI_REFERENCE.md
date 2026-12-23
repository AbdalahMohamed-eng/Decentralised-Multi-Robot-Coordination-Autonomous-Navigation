# formation_cli reference

`ros2 run langrobot_formation formation_cli <sub-command> ...` (sub-commands: `langrobot_formation/formation_cli_v2.py`;
the old numeric form is unchanged). Every argument is validated locally with the same catalogue code as the formation
manager **before** anything is sent: an invalid request never reaches the robots. Exit codes: 0 success, 1 rejected /
failed, 2 usage error.

| Sub-command | What it does | Moves robots? |
|---|---|---|
| `list` | catalogue, descriptions, parameters with defaults, ranges and units | no (no ROS needed) |
| `preview --formation F [params]` | geometry (table + diagram), then map-level planning by the mission | **no** |
| `set --formation F [params]` | same as `preview` | **no** |
| `set --formation F [params] --execute` | stationary re-assembly (all preconditions checked by the mission) | yes |
| `custom --file F.json [--preview | --execute]` | custom positions | only with `--execute` |
| `status` | mission phase, on-path formation status, last universal-formation request | no |
| `benchmark [--all | --formation F ...] --environment E --trials N` | Tier 1 planner benchmark (offline) | no |
| `<number> [--spacing ...] [--dry-run]` | legacy SetFormation interface (unchanged) | as before |

## Parameters

`--spacing --longitudinal-spacing --lateral-spacing --radius --team-distance --min-clearance` [m], `--angle`
`--orientation` [deg], `--scale` (factor), `--rows --columns --size --leader-slot --arm-front --arm-rear --arm-left
--arm-right` (whole numbers), `--center-robot` (flag), `--team-a --team-b [--team-c]` (team sizes, sum 7),
`--empty-cells I,J` (grid positions left empty), `--anchor-ahead M` (transition: leader slot M metres ahead of the
leader; default automatic 0/1/2/3/4/6 m), `--json`, `--timeout S`.
Only the parameters a formation uses are accepted ("column does not use: radius").

## Examples (from the requirements)

```bash
ros2 run langrobot_formation formation_cli list
ros2 run langrobot_formation formation_cli set --formation column --spacing 0.80
ros2 run langrobot_formation formation_cli set --formation grid --longitudinal-spacing 0.90 --lateral-spacing 0.80
ros2 run langrobot_formation formation_cli set --formation v --spacing 0.90 --angle 45
ros2 run langrobot_formation formation_cli set --formation grid --rows 2 --columns 4 --longitudinal-spacing 0.90 --lateral-spacing 0.80
ros2 run langrobot_formation formation_cli set --formation two_teams --team-a 3 --team-b 4 --spacing 0.85
ros2 run langrobot_formation formation_cli preview --formation diamond --spacing 0.90
ros2 run langrobot_formation formation_cli set --formation diamond --spacing 0.90 --execute
ros2 run langrobot_formation formation_cli custom --file formation.json --preview
ros2 run langrobot_formation formation_cli status
ros2 run langrobot_formation formation_cli benchmark --all --environment factory --trials 10
```

Notes: the 2 x 4 grid has 8 positions for 7 robots: the rear-right position stays empty (`--empty-cells` chooses
another). For formations with rows and lanes (diamond, grid, wedge, double / triple column, rectangle) `--spacing` sets
both `--longitudinal-spacing` and `--lateral-spacing` unless they are given separately. A parameter a formation does not
use is rejected and the CLI says which ones it uses. With `--execute` on a static formation the CLI prints that it will be held in simulation
only and that navigation goals are refused while it is held.
