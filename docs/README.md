# LangRobot documentation index

Start with the [project README](../README.md), then [ARCHITECTURE.md](ARCHITECTURE.md) and
[EVALUATION.md](EVALUATION.md). Every document labels its evidence (see
[EVALUATION.md](EVALUATION.md#evidence-labels)).

## Core

| Document | Content |
|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | Layers, nodes, interfaces, command path, planner, safety, what is decentralised |
| [EVALUATION.md](EVALUATION.md) | Metrics, experiments, results summary, threats to validity, reproduction |
| [SIMULATION_GUIDE.md](SIMULATION_GUIDE.md) | Build and run the simulation |
| [DEMO_COMMANDS.md](DEMO_COMMANDS.md) | Demo command sheet |
| [TEST_RESULTS.md](TEST_RESULTS.md) | Evidence log: commands, outputs, dates |
| [LEADER_FOLLOWER_ARCHITECTURE.md](LEADER_FOLLOWER_ARCHITECTURE.md) | First leader–follower prototype (superseded, kept for history) |
| [EXPERIMENT_FORMATION_ASSEMBLY.md](EXPERIMENT_FORMATION_ASSEMBLY.md) | Formation-assembly experiment design |
| [LOCAL_EXECUTION_REPORT.md](LOCAL_EXECUTION_REPORT.md) | Report of a local execution |

## Formation assembly

[formation/README.md](formation/README.md) (run, parameters, limits) ·
[formation/DESIGN.md](formation/DESIGN.md) (decisions B1 to B7) ·
[formation/CODE_REVIEW.md](formation/CODE_REVIEW.md) ·
[formation/OFFLINE_SPREAD.md](formation/OFFLINE_SPREAD.md) ·
[formation/GAZEBO_RUNS.md](formation/GAZEBO_RUNS.md) ·
[formation/REPORT_DATA.md](formation/REPORT_DATA.md)

## Formation system

[formations/FORMATION_CATALOG.md](formations/FORMATION_CATALOG.md) ·
[formations/FORMATION_GENERATION.md](formations/FORMATION_GENERATION.md) ·
[formations/FORMATION_FEASIBILITY.md](formations/FORMATION_FEASIBILITY.md) ·
[formations/FORMATION_TRANSITIONS.md](formations/FORMATION_TRANSITIONS.md) ·
[formations/FORMATION_BENCHMARKING.md](formations/FORMATION_BENCHMARKING.md) ·
[formations/FORMATION_RESULTS.md](formations/FORMATION_RESULTS.md) ·
[formations/KNOWN_LIMITATIONS.md](formations/KNOWN_LIMITATIONS.md) ·
[formations/CLI_REFERENCE.md](formations/CLI_REFERENCE.md)

## Architecture and real-world readiness

[architecture/LANGROBOT_REAL_WORLD_ARCHITECTURE.md](architecture/LANGROBOT_REAL_WORLD_ARCHITECTURE.md) ·
[architecture/LANGROBOT_DRIVE_COMMAND_OWNERSHIP.md](architecture/LANGROBOT_DRIVE_COMMAND_OWNERSHIP.md) ·
[architecture/LANGROBOT_DYNAMIC_FORMATIONS_PROPOSAL.md](architecture/LANGROBOT_DYNAMIC_FORMATIONS_PROPOSAL.md) ·
[architecture/LANGROBOT_MAPPING_MODE_PROPOSAL.md](architecture/LANGROBOT_MAPPING_MODE_PROPOSAL.md) ·
[hardware/LANGROBOT_REAL_ROBOT_READINESS.md](hardware/LANGROBOT_REAL_ROBOT_READINESS.md)

## Validation and engineering

[validation/LANGROBOT_BASELINE_RESULTS.md](validation/LANGROBOT_BASELINE_RESULTS.md) ·
[validation/TIER2_GAZEBO_RESULTS.md](validation/TIER2_GAZEBO_RESULTS.md) ·
[validation/TIER2_ENGINEERING_REVIEW.md](validation/TIER2_ENGINEERING_REVIEW.md) ·
[validation/FORMATION_PROGRAMME_CLOSURE.md](validation/FORMATION_PROGRAMME_CLOSURE.md) ·
[engineering/ARCHITECTURE_AUDIT.md](engineering/ARCHITECTURE_AUDIT.md) ·
[engineering/BUG_AUDIT.md](engineering/BUG_AUDIT.md) ·
[engineering/PERFORMANCE_AUDIT.md](engineering/PERFORMANCE_AUDIT.md) ·
[engineering/REMAINING_ISSUES.md](engineering/REMAINING_ISSUES.md)

## Research

[research/RELATED_WORK.md](research/RELATED_WORK.md) · [research/RACK_FACTORY_SPEC.md](research/RACK_FACTORY_SPEC.md)

## Upstream

[upstream/ackermann_robot_README.md](upstream/ackermann_robot_README.md): README of the third-party single-robot
base (`sseifsalama/ackermann_robot`, Apache-2.0).

## Branches

| Branch | Content |
|---|---|
| `main` | First seven-robot leader–follower prototype (2026-11-25); stale, superseded by the branches below |
| `feature/langrobot-formation` | Formation system, validation plans, results, baseline evidence |
| `feature/formation-assembly` | Assembly from scattered starts, CLI, spread and Gazebo-run tooling, this documentation (latest) |
| `feat/stage1-single-robot-mapping` | Stage 1 single-robot mapping report |
| `claude/b1-baseline-evidence` | B1 baseline evidence with Gazebo and RViz screenshots |
| `claude/mapping-pipeline-import` | 1/2/7-robot mapping pipeline (`mapping_pipeline/`) |
| `claude/mapping-experiment-1-2-7` | Mapping experiment design around the existing Tier 1/Tier 2 results |
| `feat/semantic-offline`, `feat/semantic-factory` | Semantic-mapping metrics and offline evaluation (metrics-spec 1.0) |
