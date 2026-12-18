# Consolidating `~/ackermann_ws` into this repository

Decision: ADR 0001. **Run this from a Claude Code session on the developer's machine** (it has a shell and
can run `git`); a cloud session can only read the machine's folders and cannot push their contents.

## What was found (read-only listing, 2026-12-18; contents not audited)

| Location in `~/ackermann_ws` | What it appears to be |
|---|---|
| `src/ackermann_robot/` | upstream robot repo **with the project's own packages inside it**: `langrobot_bringup`, `langrobot_formation`, `langrobot_mapscale`, `langrobot_msgs`, `langrobot_stage1` (the most recently modified tree) |
| `mapping_dev/` | own git repo (1 commit): `measure/`, `recorder/`, `pilot/`, `worlds/` (rack worlds), `run_experiment.sh`, and `ws/src/langrobot_mapping` (coordinator, map merge, team obstacles, localisation bridge) |
| `formation_dev/` | `src/` formation package + `formations_increment1_2.patch` + `base/` snapshot |
| `mapscale_dev/`, `stage1_dev/`, `integration/` | development copies/snapshots (`live_snapshot/`, `src/`, `ws/`) |
| `validation_logs/` | dated run folders (20261203, 04, 16, 17, 18), `closure_formation_20261204` (evidence manifest, SHA-256, diffs), `run_all_20261217.log` |
| `benchmark_results/` | tier1/tier2 runs |
| `*.tar.gz`, `build/ install/ log/` | backups and build output (do **not** commit) |
| `~/langrobot_maps/` | saved maps (`.pgm/.yaml`) and mission JSON |

## Target layout
```
src/langrobot_msgs  langrobot_formation  langrobot_bringup  langrobot_mapscale  langrobot_stage1
src/langrobot_mapping            (from mapping_dev/ws/src)
tools/measure  tools/recorder  tools/pilot   (from mapping_dev)
worlds/        (rack worlds + warehouse copy, with SHA-256 in worlds/MANIFEST.md)
experiments/   (run_experiment.sh, start_layouts.yaml, configs)
docs/          (existing + evidence index; large outputs NOT committed)
upstream: src/ackermann_robot stays a submodule, or a fork if local edits to upstream files exist
```

## Steps (one branch, one commit per package)
1. Decide which of `src/ackermann_robot/langrobot_*` vs `formation_dev/src` vs `base/` is current
   (compare mtimes and diffs); the newest `src/ackermann_robot` tree is the likely winner. Write the answer in
   the PR description.
2. Check `git -C src/ackermann_robot status` and `diff` against upstream to find local edits to **upstream**
   files. Those must go to a fork or a patch, never silently into this repo.
3. Copy packages, remove `COLCON_IGNORE` only where needed, keep file history notes in the commit message.
4. Secrets scan before committing: `certs/*.pem`, API keys, `.env`, tokens.
5. Move run outputs out of git; commit only manifests, `evidence_sha256_manifest` style indexes and the small
   result JSON/MD tables.
6. Build from a clean workspace: `colcon build`, `colcon test`; run the existing smoke tests; **launch the
   7-robot formation and a mapping run in Gazebo and look at RViz** (CLAUDE.md §1). Record in
   `docs/TEST_RESULTS.md` with the developer's actual command output.
7. Update `docs/TEST_RESULTS.md`: replace "NOT RUN" rows only with evidence that exists.

## Prompt to paste into Claude Code on the developer's machine
> Read `CLAUDE.md` and `docs/CONSOLIDATION_PLAN.md` in this repo. Work in `~/ackermann_ws`. Follow the plan steps 1–5
> on a new branch `claude/consolidate-ackermann-ws`, one commit per package, never touching
> `src/ackermann_robot` upstream files, never committing build outputs, tarballs, certificates or keys. Stop
> after step 5 and show me `git status`, the secrets-scan output and the diff against upstream. Do not claim
> anything works until I have run it in Gazebo and RViz.
