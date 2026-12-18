# Consolidation status: `~/ackermann_ws` vs this repository

Read-only inspection of the developer's machine and of GitHub, 2026-12-18. Corrects the first version of this
file, which assumed little was on GitHub.

## What is already on GitHub (branches, not `main`)

| Branch | Contents | Notes |
|---|---|---|
| `feature/langrobot-formation` | the whole `ackermann_robot` tree + `langrobot_bringup/formation/msgs`, docs, validation scripts, baseline evidence incl. Gazebo + RViz screenshots | 288 files vs `main`; last commit 2026-12-16 |
| `feat/stage1-single-robot-mapping` | Stage 1 single-robot mapping run, report, rosbag (33 MB) | run 1 recorded as STUCK, 0 collisions |
| `feat/semantic-factory` | semantic mapping study: factory world (48 x 30 m, 127 objects), inventory, frozen metrics spec | no results yet |
| `feat/semantic-offline` | synthetic offline harness, association, ROS 2 package files, A1/A2 amendments | synthetic only; never built |
| `claude/mapping-pipeline-import` (new) | `mapping_dev` copied to `mapping_pipeline/` + the 2026-12-18 comparison | tests partly need the full workspace |
| `claude/mapping-experiment-1-2-7` (this branch) | rules, experiment specs, ADRs, ruff/pre-commit/CI | docs and tooling only |

`main` still holds only the 2026-11-25 prototype; none of the above is merged into it.

## What is still only on the developer's machine
- Local branch `feat/formation-transitions` (the checked-out branch in `src/ackermann_robot`) and its commits.
- `mapscale_dev/` (`langrobot_mapscale`) and `stage1_dev/` snapshots; `integration/` snapshots.
- Raw run folders in `validation_logs/` (thousands of files; keep out of git, keep manifests + SHA-256).
- `~/langrobot_maps/`.
- Edits to **upstream** files recorded in the 2026-12-04 diff: `ackermann_description/urdf/robot.xacro`,
  `ackermann_hardware/src/ackermann_system.cpp` and its `.hpp`, plus a new `ultrasonic.xacro`. They live on the
  feature branch; decide fork vs patch before merging.

## Remote layout on the machine
`src/ackermann_robot` is a clone of `sseifsalama/ackermann_robot` (`origin`) with a second remote `mine` =
this repository. So pushing from there to `mine` is the existing path; no separate sync tool is needed.

## Next steps
1. Push `feat/formation-transitions` (and `mapscale`/`stage1` work if wanted) to `mine` from the machine.
2. Open PRs for the branches above in dependency order; merge only what has recorded Gazebo + RViz evidence.
3. Decide the upstream-edit strategy (fork `sseifsalama/ackermann_robot` or keep a patch series).
4. Keep raw logs out of git; commit manifests and result tables only.
5. Reconcile the semantic-factory study with `EXPERIMENT_CAMERA_MAPPING.md` (see that file).
