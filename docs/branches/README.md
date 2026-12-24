# Branches

Each feature has one branch and one guide. `main` holds the newest version. The features build on each other, in this order:

```mermaid
flowchart LR
  F[feature/formation] --> S[feature/sector-division] --> D[feature/leader-direction] --> T[feature/terminal] --> M[main]
  T --> C[feature/depth-camera] --> P[feature/2d-to-3d]
  X[feat/semantic-offline]
```

| Branch | In one sentence | Guide |
|---|---|---|
| `feature/formation` | one leader and six followers, and driving into a formation | [formation.md](formation.md) |
| `feature/sector-division` | seven robots divide a hall, map it and make one map | [sector-division.md](sector-division.md) |
| `feature/leader-direction` | the leader chooses how the hall is cut | [leader-direction.md](leader-direction.md) |
| `feature/terminal` | one command for everything, installer, automatic checks | [terminal.md](terminal.md) |
| `feature/depth-camera` | depth cameras instead of LiDARs, one to seven robots | [depth-camera.md](depth-camera.md) |
| `feature/2d-to-3d` | the robots take photos, and the photos become a 3D model of the hall | [2d-to-3d.md](2d-to-3d.md) |
| `feat/semantic-offline` | separate study, not in `main`: naming the objects in a map | [semantic-offline.md](semantic-offline.md) |

To work with one branch:

```bash
git switch feature/formation
```

Words used for results: **GAZEBO-EXECUTED** ran in the simulator, **PLANNED** was only calculated. Nothing has run on physical robots.
