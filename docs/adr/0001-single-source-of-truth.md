# ADR 0001: one repository is the source of truth

Status: accepted 2026-12-18 (developer's choice). Date: 2026-12-18.

## Context
Work is spread over `~/ackermann_ws` (`mapping_dev`, `formation_dev`, `mapscale_dev`, `stage1_dev`,
`integration`, `validation_logs`, several snapshot copies and tarballs) while the GitHub repo holds only an
early formation prototype. Claude cloud sessions can only see GitHub.

## Decision
Consolidate the live code and the evidence index into this repo, on branches, one package per commit series,
keeping history of the *current* state, not the snapshots. Large run outputs stay out of git.

## Consequences
+ Cloud sessions, CI and reviews see the real project. + One place for rules (`CLAUDE.md`).
− Consolidation costs time once. − Raw logs/videos need a separate store; the repo keeps manifests + SHA-256.
