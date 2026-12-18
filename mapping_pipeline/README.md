# mapping_pipeline (imported from `~/ackermann_ws/mapping_dev`, 2026-12-18)

The developer's 1/2/7-robot mapping pipeline: coordinator + map merge (`src/langrobot_mapping`), measurement
and plots (`measure/`), recorder/renderer (`recorder/`), pilot probe, rack worlds, and `run_experiment.sh`.
Imported file-for-file (the original 1-commit git history in `mapping_dev/.git` is not preserved).

**Not run by the importer.** Everything here was produced and run on the developer's machine; the importer
(a cloud session without ROS/Gazebo) only copied files and ran the ROS-free tests.

- `results/comparison_20261218.md` and `results/run_all_20261217.log` are the developer's own measurements
  (1 / 2 / 7 robots, baseline vs guard + reservation; the 17 Dec log shows the 7-robot run failing to start
  with 4 of 7 Nav2 stacks up). Raw run folders stay on the developer's machine (`validation_logs/`).
- Offline tests in the cloud: `measure/` 27 passed, 1 skipped, **3 failed**; `src/langrobot_mapping/test`
  16 passed, **1 failed**. All 4 failures are `FileNotFoundError`: the tests read world/config files that
  live in the `ackermann_robot` tree (`factory.sdf`, `factory_dense.sdf`, the warehouse world, Nav2 params),
  which is not part of this import. They need the full workspace to run.
- Depends on the `ackermann_robot` workspace (`langrobot_bringup`, `ackermann_bringup`, `ackermann_simulation`)
  from branch `feature/langrobot-formation` and its `sim_run.sh` wrapper.
- Per `CLAUDE.md`, nothing here counts as verified in this repo until evidence is recorded in `docs/TEST_RESULTS.md`.
