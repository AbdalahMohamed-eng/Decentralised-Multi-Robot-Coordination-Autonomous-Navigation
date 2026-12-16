# Formation generation

Code: `langrobot_formation/formation_catalog.py` (pure Python, no ROS; 51 unit tests in
`test/test_formation_catalog.py`). Catalogue with diagrams: FORMATION_CATALOG.md.

## Data model

| Concept | Where | Notes |
|---|---|---|
| Permanent robot identity | `config/robots.yaml` (registry) | IDs 1-7, ID 1 = leader. Never part of a shape, never changed by a formation |
| Formation type | `CATALOG[name]` | name, aliases, description, typed parameters (default, range, unit), generator |
| Slot | `Slot(x, y, yaw, team)` | formation frame: x forward, y left [m], yaw [rad]; slot 0 = the leader's slot at the origin |
| Shape | `build(name, params)` | slots + validated parameters + level + drivability + geometry problems with the affected slots |
| Assignment | `formation_feasibility.assign_squared` | robot ID -> slot index, decided per place from the robots' poses (FORMATION_FEASIBILITY.md) |
| Team / role | slot `team` label; leader = registry | team membership comes from the slot the robot is assigned to |

## Generation pipeline (`build`)

1. Resolve the name (name, alias, or the old numbers 0-4).
2. Reject unknown parameters; every number must be finite, inside its range, whole where required.
3. Generate the slots with the type's generator (front-most / leader slot first).
4. Move the slot chosen by `leader_slot` to index 0 and translate it to the origin, multiply by `scale`, rotate by
   `orientation_deg` (slot headings rotate with the formation).
5. Geometry check (`geometry_problems`): duplicate positions; complete-footprint overlap of the oriented 0.34 x 0.21 m
   rectangles; footprint gap >= 0.20 m; centre distance >= `min_clearance` (default 0.70 m); extent <= 12 m. Problems
   name the affected slot indices and are never "fixed" silently.
6. Drivability (`_drivable`): every robot in the leader's lane, leader front-most, orientation 0, all facing forward,
   >= 0.70 m along the path, depth <= 7.5 m (the existing column limits). Everything else is static only.

## Parameters

Every formation: `orientation_deg`, `scale`, `min_clearance`, `leader_slot`, `robot_count` (2-7 for geometry; execution
needs all 7). Per formation: see FORMATION_CATALOG.md / `formation_cli list`. Seven robots do not fill every
pattern: grids, rectangles and squares leave the rearmost positions empty unless `empty_cells` names others; team
formations split 7 as evenly as possible unless `team_sizes` / `--team-a ...` say otherwise.

## Custom formations

JSON file (`formation_cli custom --file F.json`), one position per robot, formation frame, metres / radians:

```json
{"name": "example", "positions": [[0, 0], [-0.8, 0.8], [-0.8, -0.8], [-1.6, 1.6], [-1.6, 0], [-1.6, -1.6], [-2.4, 0]],
 "teams": ["A", "A", "A", "B", "B", "B", "B"], "leader_slot": 0, "orientation_deg": 0, "min_clearance": 0.7}
```

Only `positions` is required; a third value per position is the heading. Unknown keys, non-lists, wrong lengths,
non-finite numbers and inconsistent yaw lists are rejected. Example: `examples/custom_example.json` (the requirement's
example: GEOMETRY_VALID, minimum centre distance 0.80 m, static only).

## Interfaces

* `langrobot_msgs/srv/ConfigureFormation` (new): typed fields for every parameter, `float64` custom coordinates,
  `action` PREVIEW / EXECUTE, `anchor_ahead_m`. Arrays and sentinels are validated in `formation_request.py`.
* `langrobot_msgs/msg/FormationPlan` (new, latched `/langrobot/formation_plan`): map-level result and progress
  (state, level, world slots, assignment, problems, alternatives, metrics).
* `SetFormation.srv`, `/langrobot/set_formation` and `formation_cli <number>` are unchanged (backward compatible);
  `formation_geometry.py` is untouched and still drives the on-path transitions.
