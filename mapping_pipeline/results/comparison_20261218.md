
### 1 robot

| Metric | Without (baseline) | With guard + reservation |
|---|---|---|
| Stop condition | PLATEAU | TIME_LIMIT |
| Sim time to stop (s) | 658.0 | 1201.0 |
| Coverage % (final) | 57.9 | 66.47 |
| Time to 25 % (sim s) | 78.0 | 78.0 |
| Time to 50 % (sim s) | 338.0 | 208.0 |
| Time to 75 % (sim s) | not reached | not reached |
| Total path length (m) | 59.89 | 127.18 |
| Goal attempts | 49 | 81 |
| Min robot-robot centre distance (m) | n/a | n/a |
| Min robot-robot outline gap (m), only reported below 0.8 m | n/a | n/a |
| Robot-robot contacts (gap <= 5 mm) | 0 | 0 |
| Deepest penetration (mm) | 0.0 | 0.0 |
| Contacts with obstacles / all contacts | 0 / 0 | 0 / 0 |
| Duplicated exploration, team (by another robot) | 0.0 | 0.0 |
| Overlap ratio | 0.0 | 0.0 |
| CPU mean / peak (% of 8 cores) | 38.9 / 45.1 | 44.1 / 49.7 |
| RAM mean / peak (GB) | 4.26 / 4.33 | 4.44 / 4.5 |
| Wall / sim ratio | 1.0 | 1.0 |
| Reservation requests / granted / denied (route, parked) | n/a | 54 / 54 / 0, 0 |
| Guard: commands changed / of commands; slow, stop, stop_inside, yield_back | n/a | 0 / 5654; 0, 0, 0, 0 (0 episodes) |

### 2 robots

| Metric | Without (baseline) | With guard + reservation |
|---|---|---|
| Stop condition | TIME_LIMIT | TIME_LIMIT |
| Sim time to stop (s) | 1201.0 | 1201.0 |
| Coverage % (final) | 94.46 | 82.38 |
| Time to 25 % (sim s) | 43.0 | 42.0 |
| Time to 50 % (sim s) | 113.0 | 112.0 |
| Time to 75 % (sim s) | 498.0 | 957.0 |
| Total path length (m) | 230.78 | 148.87 |
| Goal attempts | 130 | 163 |
| Min robot-robot centre distance (m) | 1.199 | 1.14 |
| Min robot-robot outline gap (m), only reported below 0.8 m | n/a | n/a |
| Robot-robot contacts (gap <= 5 mm) | 0 | 0 |
| Deepest penetration (mm) | 0.0 | 0.0 |
| Contacts with obstacles / all contacts | 0 / 0 | 0 / 0 |
| Duplicated exploration, team (by another robot) | 0.3419 | 0.693 |
| Overlap ratio | 0.4259 | 0.5978 |
| CPU mean / peak (% of 8 cores) | 58.3 / 68.3 | 60.8 / 70.6 |
| RAM mean / peak (GB) | 4.63 / 4.72 | 4.84 / 4.96 |
| Wall / sim ratio | 1.03 | 1.04 |
| Reservation requests / granted / denied (route, parked) | n/a | 69 / 61 / 2, 6 |
| Guard: commands changed / of commands; slow, stop, stop_inside, yield_back | n/a | 0 / 9148; 0, 0, 0, 0 (0 episodes) |

### 7 robots

| Metric | Without (baseline) | With guard + reservation |
|---|---|---|
| Stop condition | PLATEAU | TIME_LIMIT |
| Sim time to stop (s) | 1166.0 | 1201.0 |
| Coverage % (final) | 93.74 | 72.17 |
| Time to 25 % (sim s) | 26.0 | 29.0 |
| Time to 50 % (sim s) | 71.0 | 84.0 |
| Time to 75 % (sim s) | 466.0 | not reached |
| Total path length (m) | 525.28 | 287.78 |
| Goal attempts | 612 | 618 |
| Min robot-robot centre distance (m) | 0.236 | 0.294 |
| Min robot-robot outline gap (m), only reported below 0.8 m | 0.004 | 0.013 |
| Robot-robot contacts (gap <= 5 mm) | 1 | 0 |
| Deepest penetration (mm) | 0.0 | 0.0 |
| Contacts with obstacles / all contacts | 0 / 1 | 0 / 0 |
| Duplicated exploration, team (by another robot) | 0.9671 | 0.9519 |
| Overlap ratio | 0.909 | 0.874 |
| CPU mean / peak (% of 8 cores) | 97.9 / 100.0 | 98.7 / 100.0 |
| RAM mean / peak (GB) | 7.11 / 7.46 | 7.57 / 7.75 |
| Wall / sim ratio | 6.92 | 7.6 |
| Reservation requests / granted / denied (route, parked) | n/a | 144 / 103 / 7, 34 |
| Guard: commands changed / of commands; slow, stop, stop_inside, yield_back | n/a | 884 / 58773; 264, 55, 481, 84 (12 episodes) |
