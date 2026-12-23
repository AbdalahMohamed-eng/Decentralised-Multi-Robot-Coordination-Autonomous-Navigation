# Formations

Two different things carry this name:

1. **Start formation of an exploration.** The robots are placed in the shape and then divide the hall: `./langrobot explore --formation wedge`.
2. **Assembly.** Seven robots stand scattered and *drive* into the shape: `./langrobot assemble --formation wedge`.

## The nine formations

| Name | Robots | Shape |
|---|---|---|
| column | 2-7 | one behind the other |
| row | 2-7 | side by side |
| two_teams | 3-7 | two short columns, one behind the other |
| double_column | 3-7 | two columns side by side |
| v | 3-7 | a V with the leader in front |
| wedge | 3-7 | a filled triangle |
| circle | 3-7 | a ring |
| diamond | 4-7 | a rhombus |
| cross | 5-7 | a cross |

Distance between neighbours: 0.7 to 3.0 m, default 0.8. The library behind it has 22 shapes ([catalogue](../formations/FORMATION_CATALOG.md)).

## How an assembly works

```mermaid
flowchart LR
  A[where is everybody?<br/>10 readings per robot] --> B[who takes which place?<br/>Hungarian method] --> C[one path per robot<br/>Hybrid A*, forward driving]
  C --> D[start times so that<br/>no two robots meet] --> E[drive] --> F[all within tolerance<br/>for 10 s: assembled]
```

- The planner knows the map of the warehouse beforehand.
- Two plans are made from different readings; the shorter one that works is used.
- "Assembled" means: every robot within 0.15 m of its place for 10 s, measured with the simulator's true positions.
- Column and two_teams can then drive. The other shapes are held in place.

## Use

```bash
./langrobot assemble --robots 7 --distance 0.8 --formation diamond --watch
```

```bash
./langrobot assemble --formation wedge --plan-only
```

While a `follow` simulation runs, a new shape can be sent from a second terminal:

```bash
./langrobot formation circle
```

## Results

GAZEBO-EXECUTED on 2026-12-19, 7 robots, 0.8 m, scattered start 2, one run each, checked by the owner: two_teams 78 s, double_column 77 s, column 78 s,
circle 82 s, v 76 s, cross 81 s, wedge 80 s, diamond 93 s. One run each does not show which is fastest.

**row did not work** in the warehouse: one place would be 0.21 m from a pillar, 0.27 m are required. The rule was not loosened.
Details: [formation/README.md](../formation/README.md).

## Limits

- Only teams of seven were run in Gazebo; smaller teams are planned and tested offline.
- One central planner. The followers' positions come from the simulator with added noise.
- An exploration that starts from a wedge or a row ran in Gazebo; starts from the other shapes ran only offline.
