# ADR 0001: sensor profiles, two-phase exploration and failure handling in langrobot_mapscale

Date: 2026-12-22. Status: accepted by the owner's request of 2026-12-22 (sensor, formation, world, failures, real robots);
details chosen during the night, to be confirmed by the owner. Evidence: docs/TEST_RESULTS.md 5s and later.

## Context

`strategy:=sector_division` was built for one hall (the depot), a 7-robot column and a 360 degree LiDAR. Offline tests showed
that it ended with 54.5 % in a building with rooms, never started with a depth camera in open space, and stopped for good when
the leader failed.

## Decisions

1. **Sensor profiles** (`config/sensors.yaml`, `sensor:=lidar|rgbd`). Everything that depends on the range sensor is data:
   pose, field of view, range. A direction outside the field of view is *not seen*, never *free*. The depth camera is turned
   into a planar scan by our own node (`depth_scan.py`), not by depthimage_to_laserscan, because that one looks at one pixel
   row and does not keep "nothing there" and "not measured" apart.
   Rejected: one code path per sensor; a 3-D map (cost, and Nav2 here is 2-D).
2. **Two phases.** The hall's regions first (owner's rules unchanged); when they are finished and at least 1 m of new frontier
   is left, the existing `coop` allocation goes on. Rejected: a new division per room (the leader would have to measure every
   room; much more code).
3. **The planner gets the teammates through its static map** (`/<robot>/map_nav`), refreshed every second. Nav2's obstacle layer
   ignored teammates beyond 8 m and kept old marks. The local costmap and the whole safety chain are unchanged.
4. **Failure handling in the allocator** (`health.py`), which is the team's heartbeat: without it for 10 s the robots stop.
   The allocator itself stays a single point of failure: see Consequences.
5. **One launch file for simulation and robots** (`mode:=sim|robot|station`), so that the robots run what was tested.
6. **An offline simulator with the real nodes** (`eval/fastsim.py`) for breadth; Gazebo stays the only evidence for "works".

## Consequences

- The central nodes (allocator, merger, coordinator, reservation) run on one computer. If it fails, every robot stops safely and
  the mission ends. A standby station is future work (CLAUDE.md asks for decentralised by default).
- Start poses must be known (as before). On real robots they have to be measured.
- A camera team needs more time than a LiDAR team (narrower and shorter view).
- PROVISIONAL numbers are marked in the code; they come from offline runs and few Gazebo runs.
