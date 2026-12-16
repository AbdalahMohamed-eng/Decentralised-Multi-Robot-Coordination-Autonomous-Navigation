# Tier 2 Gazebo benchmarking: method, executed matrix, deviations, reproduction

* **Plan:** `TIER2_GAZEBO_TEST_PLAN.md`: 91 trials / 38 sessions, approved 2026-12-04 with its 9 decisions (hold 10 / 60 s,
  ground-truth outline gap >= 0.10 m hard limit, E-stop 1.0 s / 1.5 s / 0.10 m, static heading 0.6 rad, one re-run).
* **Amendment 1 (owner):** E-stop trials only in the dense factory and the warehouse (E-01 FO -> FD, E-04 FO -> WH).
* **Amendment 2 (owner): lean plan.** S01 + S02L, SA, SB, SC = 22 trials (`matrix_lean.json`); the other 69 trial IDs
  are not run. F-03 ran in FD instead of FO, F-05 in FO instead of WH.
* **Harness** (`langrobot_bringup/scripts/validation/`): `tier2_matrix.py` (matrix as data, count checks),
  `probe_universal.py` `uf_session` (session runner, per-trial verdicts against the approved criteria, safety and
  recovery separate, dependency blocking, operator procedure after a failed step), `tier2_dryrun.py` (offline: every trial
  ID recorded exactly once whatever fails; full and lean plan), `tier2_aggregate.py` (records, failures, summary).
  No algorithm, safety or margin change.

## Executed vs planned

| Session | Planned start | Executed | Deviation |
|---|---|---|---|
| S01 | after approval | 10:57-11:10 (first start stopped after 1 min to raise the session time-out 3 600 -> 7 200 s; no trial had run) | none in content |
| S02L | after S01 | 12:03-12:22 | started 52 min late: a watcher of mine matched its own `pgrep` pattern and held the queue (fixed; no trial affected) |
| SA | after S02L | 12:23-12:33 lost to B-27 -> re-run T2r1 13:41-13:56 | approved re-run policy |
| SB | | 12:33-13:10 | |
| SC | | 13:11-13:41 | |

## Reproduction

```bash
cd ~/ackermann_ws/src/ackermann_robot/langrobot_bringup/scripts/validation
python3 tier2_dryrun.py
./regress.sh T2 'uf_session:S01@factory#1' 'uf_session:S02L@factory#1' 'uf_session:SA@warehouse#1' 'uf_session:SB@factory_dense#1' 'uf_session:SC@factory#1'
python3 tier2_aggregate.py ~/ackermann_ws/benchmark_results/<tier2 dir> ~/ackermann_ws/validation_logs/<date>
```
Software state: `environment.json` (git HEAD e5237b6 + hashed uncommitted diff, source / world hashes, matrix hashes).

## Known measurement limitations

* F-05 detection time is not measurable (the radio injector blocks for the 3 s interruption before timing starts).
* Tracking deviation is the mission's estimate (2 cm positioning noise), clearances and errors are ground truth.
* One deployment seed (1); 22 trials in 5 sessions; RTF ~0.3. Initial evidence, not statistics.
