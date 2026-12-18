# ADR 0002: logic in ROS-free modules, ROS nodes are thin wrappers

Status: accepted (already the pattern in `formation_logic`, `fleet_logic`, `mapping_logic`).

## Decision
Algorithms (geometry, assignment, map merge, metrics) live in pure-Python modules with unit tests that run
without ROS; nodes only translate messages. New code follows this.

## Consequences
+ Tests run in CI and in cloud sessions. + Easier to reason about. − Unit tests do not prove ROS wiring:
that still needs Gazebo + RViz evidence (`CLAUDE.md` §1).
