# Assigning a robot team to unexplored places: least time, least overlap

Reading notes for the report writer
- Every cited source below was opened; the journal version of FAME only as its abstract page. Percentages marked "(calc.)" were computed here from the paper's own table; "(plot)" means read by eye from a figure, so plus or minus a few percent.
- "(page reader)" marks numbers that an automatic page reader pulled from the HTML version, not checked against the table by hand. Re-check before using in a thesis: FALCON, FAEP, HEHA, VORL-EXPLORE, CoRelNav.
- **Overlap is not one quantity.** Most papers measure area SEEN by two or more robots (typical values 10 to 80 %). The project's 13 to 16 % is floor DRIVEN twice. The two cannot be compared directly.
- Nothing here was tested on the project's robots or simulator.

## 1. What do the best methods report against greedy / nearest frontier?

### Takeaway
Giving each robot a region plus a tour through it beats giving it one next frontier: about 25 to 27 % less time and 16 to 20 % less path against a central greedy allocator with 4 robots. Swapping greedy for the Hungarian method alone gives a smaller and disputed gain. The unit of work (region instead of frontier) and the inclusion of ALL robots matter more than the solver.

### Cited Findings

**Comparison table (time = time to finish exploration unless stated)**

| Method (year) | Type | Baseline | Time | Path | Overlap | Team, sensor | Real robots |
|---|---|---|---|---|---|---|---|
| [RACER](https://arxiv.org/pdf/2209.08533) (2022, T-RO 2023) | grid regions + CVRP, pairwise | central iterative greedy ("Iter") | 51.6 to 38.5 s; 49.4 to 35.8 s = -25 / -27 % (calc.) | 213 to 171 m; 202 to 169 m = -20 / -16 % (calc.) | not given | 4 drones, camera 80x60 deg, 4.5 m, 5 runs | yes, 2 and 3 drones, camera 87x58 deg |
| mTSP on frontier clusters, [same table](https://arxiv.org/pdf/2209.08533) | central tour, no regions | same "Iter" | 45.9 / 45.0 s = -11 / -9 % (calc.) | -12 / +2 % (calc.) | not given | same | no |
| Auction, [same table](https://arxiv.org/pdf/2209.08533) | market | same "Iter" | 51.6 / 50.6 s = 0 / +2 % (calc.) | 0 / +14 % (calc.) | not given | same | no |
| [Balanced graph Voronoi](https://arxiv.org/pdf/2510.24067) (2025) | weighted Voronoi on topological graph | ROAM (greedy frontier) | -14 to -33 % (calc.); 11.1 to 20.05 % vs runner-up (paper) | shortest in all 4 scenes | robot distance spread (max-min) 1.6 to 3.8 m vs 5.7 to 17 m for ROAM | 3 to 6 ground vehicles, LiDAR, to 98 % | yes, 3 TurtleBot3, 4x5 m only |
| [Graph Voronoi MR-DTG](https://arxiv.org/pdf/2408.05808) (2024) | graph Voronoi | RACER | 18.3 to 30.8 % (small maze), 22.0 to 38.3 % (large) | not given | not given | 3 / 5 / 10 drones, RGB-D 114.6 deg, 5 m in sim | yes, 6 drones (LiDAR) |
| [C2-Explorer](https://arxiv.org/pdf/2603.07699) (2026) | connectivity regions + CVRP with "stay contiguous" penalty | best of RACER / FAME | -43.1 % average | -33.3 % average | not given | 2 to 4 drones, 360 deg LiDAR, 5 m radio, 10 trials | yes, 3 drones |
| [Hierarchical regions + VRP](https://arxiv.org/pdf/2503.12876) (2025) | central VRP over regions, local TSP on robot | utility greedy with near-goal discount, mTSP, central VRP | more than 20 % better in most multi-robot cases (authors' text; bar plots only) | same claim | same claim, fewer double-seen areas | 1, 2, 4 robots, 50x30 m maps, 360 deg 6 m, 1 m/s | yes, 3 quadrupeds, LiDAR |
| [Rooms/segments + Hungarian](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/wurm08iros.pdf) (2008) | one robot per room | nearest unassigned frontier | about -9 % with 6 robots (map 1), about -18 % with 7 (map 2) (plot) | not given | no room entered by two robots (real run) | 2 to 8 robots, 20 starts each | yes, 2 robots with laser, 37x14 m |
| [Room detection MRMR](https://arxiv.org/pdf/2307.15202) (2023) | room by room | frontier based | more room area seen in 2 min: +41.8 % (2 robots), +27.5 % (3) | not given | baseline robots repeatedly entered the same rooms | 1 to 3 drones, camera model 170 deg, 5 m | yes, +30.7 % (2), +22.1 % (3), 3 trials each |
| [DMPF potential field](https://arxiv.org/pdf/2407.07409) (2024) | potential field with noise | MMPF potential field (SMMR-Explore) | real: 217 to 156 s, 429 to 225 s = -28 / -48 % (calc.) | not given | 64 to 40 %, 43 to 33 % (seen) | 2 TurtleBot2, 10 m LiDAR | yes, same start point |
| [MARVEL](https://arxiv.org/pdf/2502.20217) (2025) | learned (RL + graph attention) | nearest frontier; best baseline NBVP | makespan distance at 90 deg view: 415 to 379 m = -9 % (calc.); -14.2 % vs NBVP at 120 deg | same measure | 0.59 to 0.15 (view shared per time step) | 2 to 8 agents, 100 maps | only 4 nano drones in 4x4 m with simulated sensing |
| [COMRES-VLM](https://arxiv.org/pdf/2509.26324) (2025/26) | language-vision model as coordinator | RACER, Voronoi | medium map 254 to 212 steps = -16 % vs RACER (calc.) | not given | not given | 2 / 4 / 6 robots, 60 deg view | one search demo with a quadruped and a drone (LiDAR), no exploration figures; replans every 20 s |

- **Independent ground-robot study, Bayer and Faigl** (600 simulated trials, 12 strategies, 3 and 5 robots, LiDAR, all robots deployed from ONE start area with 15 s delay). Average exploration time with 5 robots in worlds S1 / S2 / S3: K-means mTSP 1732 / 872 / 381 s; MinPos (rank based) 1771 / 873 / 408 s; Hungarian 1790 / 788 / 421 s; closest frontier with shared map but no coordination 1965 / 930 / 465 s; closest without sharing 3812 / 1791 / 722 s — [Bayer and Faigl](https://comrob.fel.cvut.cz/papers/auro26mre.pdf)
  - Against "closest with shared map": mTSP -12 / -6 / -18 %, Hungarian -9 / -15 / -9 %, MinPos -10 / -6 / -12 % (calc.). The shared map itself is worth far more (about -36 to -48 %, calc.) than the allocator.
  - A tour per robot WITHOUT first splitting the goals is worse than greedy: 2210 / 1033 / 463 s — [same](https://comrob.fel.cvut.cz/papers/auro26mre.pdf). So "cluster first, tour second" is essential.
  - Average share of the building seen per robot, 5 robots: mTSP 38 %, MinPos 40 %, Hungarian 39 %, closest 43 % (ideal would be 20 %) — [same](https://comrob.fel.cvut.cz/papers/auro26mre.pdf)
- **Seven-robot simulation evidence** (92 880 trials, m = 3, 5, 7, sensor 3, 5, 7 m, small spread around a common start). Ratio to the best known time at m = 7, 5 m sensor, immediate replanning, median read from Fig. 4a (plot): in-turn greedy about 1.3, cheapest-pair-first about 1.1, Hungarian about 1.05, mTSP about 1.1, MinPos about 1.25. In-turn greedy also has by far the widest scatter. The authors conclude that mTSP has the lowest expected time at every replanning rate and that cheapest-pair-first and Hungarian perform about equally — [Faigl, Simonin, Charpillet 2014](https://comrob.fel.cvut.cz/papers/eumas14mre.pdf). Limits: omnidirectional robots and omnidirectional sensor.
- **Older conflicting evidence on "optimal" assignment.** A search over all assignments was only slightly, and not significantly, better than sequential greedy with utility reduction (45 runs per setting) — [Burgard et al. 2005](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/burgard05tro.pdf)
- **Why regions beat frontiers.** RACER ablation: pairwise allocation of frontier clusters 48.6 / 47.5 s, of grid regions by mTSP 44.0 / 41.7 s, regions plus workload capacity (CVRP) 38.9 / 35.4 s — [RACER Table I](https://arxiv.org/pdf/2209.08533)
- **Regions must follow walls and racks.** Dropping the connectivity graph raised C2-Explorer's time from 43.0 to 90.1 s; dropping only the contiguity penalty raised time 20.2 % and path 35.1 % — [C2-Explorer Table III](https://arxiv.org/pdf/2603.07699). Plain grid cells merge areas that are not connected — [same](https://arxiv.org/pdf/2603.07699)
- **An exact solver is not needed.** One round of pairwise swaps gives tours only 2.4 % longer than a central VRP for 7 robots and 50 targets — [RACER Table IV](https://arxiv.org/pdf/2209.08533)
- **Published rankings contradict each other.** In offices RACER beats FAME (128.1 vs 142.6 s, 2 drones) — [C2-Explorer](https://arxiv.org/pdf/2603.07699); in forests FAME beats RACER clearly (118.2 vs 225.6 s, 6 drones, sparse) — [Lewis Devassy et al. 2026](https://arxiv.org/pdf/2604.03042). Rankings depend on world and sensor.
- **Least overlap is not least time.** Five robots, open world, time to 95 % and share of area mapped by two or more: MARVEL 288.8 s with 9.4 %; RRT 231.2 s with 20.9 %; planner that knows every teammate's plan (DMCE-Global) 107.8 s with 35.7 % — [Jamwal et al. 2026, Table I](https://arxiv.org/pdf/2609.22726). The potential field MMPF had the lowest momentary overlap at 90 deg view (0.059) but the second-longest distance (472.9 m vs 414.6 m for nearest) and finished only 90 % of runs — [MARVEL Table II](https://arxiv.org/pdf/2502.20217). Over a whole run its overlap was high in the other study (48 to 70 %) — [Jamwal et al. Table I](https://arxiv.org/pdf/2609.22726)
- **Overlap grows with team size.** Forest, same method: 50 % with 5 robots, 62 % with 8, 74 % with 12 — [Jamwal et al. Table II](https://arxiv.org/pdf/2609.22726). Going from 7 to 9 robots changes time very little — [Bayer and Faigl](https://comrob.fel.cvut.cz/papers/auro26mre.pdf)
- Repeats used in the literature: 5 runs (RACER), 10 (C2-Explorer, MR-DTG, Jamwal), 100 maps (MARVEL). The same planner varies a lot between runs: RACER 89.3 +/- 27.5 s with 4 drones — [C2-Explorer Table II](https://arxiv.org/pdf/2603.07699)

### Inferences
- The present allocator (in turn, idle robots only, single next frontier) is close to the in-turn greedy of the 2014 seven-robot study, one of its two weakest strategies (that version had no near-teammate discount, so the gap to ours may be smaller).
- **Hungarian over idle robots only will change little.** At a 1 s period usually just one robot is idle, and a one-row assignment IS greedy. The gain needs all seven robots, driving ones included, in the problem.
- The near-teammate discount should use driving distance. Two neighbouring aisles are 1 to 2 m apart in a straight line but may be 10 m or more apart by road; a straight-line discount pushes robots away from aisles that nobody covers. Supported by the finding in section 3 on corridors.

#### Ranked recommendation (what to change first; evidence in sections 1 to 6)

Fix the tail and dead goals first, then replace single-goal greedy by balanced regions with tours for all seven robots. Do not chase zero overlap with stronger repulsion: the evidence shows that it can cost time.

**(a) For time**

| Rank | Change | Why this place | Expected effect here (inference) | Works on real robots? |
|---|---|---|---|---|
| 1 | Tail rule: test visibility before driving, drop unseeable places, stop by gain per second, park finished robots | more than half of the mission is after 95 % | largest; size unknown until logs are split | rule-based part is plain geometry; the published stopping rule was tested in simulation and on real-world maps |
| 2 | Cancel dead goals each second, for driving robots too | very small change | 4 to 10 % path, maybe more with seven robots | yes in principle; published tests are simulated |
| 3 | Balanced regions + tour for all seven, regions = connected aisles, cost = car-like driving time | strongest evidence against central greedy | 10 to 25 % of time to 95 % | yes, drones, quadrupeds, small ground robots; not car-like |
| 4 | Collect leftovers in the region before leaving it; prefer near places that are far from everything else | prevents the tail being created | 9 to 17 % path in single-robot tests | simulated evidence only |
| 5 | First-wave dispersion | only affects the start | at most about 10 to 35 s | used in competition, no ablation |

**(b) For overlap**

| Rank | Change | Reason |
|---|---|---|
| 1 | Balanced connected regions, one owner per aisle | the family with real-run evidence that two robots do not enter the same room (Wurm 2008, MRMR 2023; not shown for aisles) |
| 2 | First wave by region, farthest first | removes the joint-start peak |
| 3 | Cancel dead goals | removes drives to places already seen |
| 4 | Near-teammate discount by driving distance, not straight line | stops wrong pushes between neighbouring aisles (inference) |
| 5 | Remove teammates from depth images | false obstacles cause second visits |
| last | Stronger repulsion or learned planner | lowest overlap but slower or untested on such robots |

**Minimal algorithm that covers ranks 2 to 5 (runs every second, central)**
1. Cancel dead goals.
2. Build connected unknown regions from the shared map; an aisle is one region; drop regions that no reachable pose can see.
3. Estimate work per region: driving time inside plus entry cost for a 0.8 m radius.
4. Split regions among all seven robots with equal finishing time as target (cheapest-pair start, then pairwise swaps; swaps came within about 2.4 % of a full solver for 7 robots). Extra cost for non-neighbouring regions and for changing the owner.
5. Order each robot's regions as an open tour; small leftovers of the present region come first.
6. Send the first pose WITH heading, plus the next ones as a queue for radio loss.
7. Region returns to the pool after a time-out without progress.

**Testing with a single simulator run**
- Differences of 5 to 15 % cannot be shown by one run: published scatter for one planner is often 10 to 30 %. Choose between allocators offline on recorded maps or in a light 2D simulation with many seeds, old method as control, then use the one Gazebo run as an end-to-end check only.
- Report separately: time to 50, 90, 95, 99 %; total distance; floor driven twice without the first metres; area seen twice; time per cause after 95 %.

### Gaps
- SMMR-Explore's original paper (site refused access) and the Science Robotics 2023 paper on multi-resolution exploration were not opened. Do not quote numbers from them. MMPF numbers above come from other authors' re-tests.
- Faigl/Kulich 2012, 2013 and 2015 papers: site did not answer. Not used.
- No study found with exactly 7 robots, narrow rack aisles and forward cameras.
- All "expected effect" values are transferred from other robots and worlds; none is measured for seven car-like camera robots.
- Open code found is ROS 1 (FAME repository: ROS Noetic, GPLv3 — [repository](https://www.github.com/VIS4ROB-lab/fast_multi_robot_exploration); SMMR-Explore: ROS Melodic — [repository](https://github.com/efc-robot/SMMR-Explore)). Treat as reference for the algorithm, not as a drop-in part.

## 2. Which are proven with limited field of view and with car-like robots?

### Takeaway
Limited forward cameras: well proven, but almost only on drones that turn on the spot. Car-like robots: no paper was found that tests multi-robot exploration on real Ackermann robots. The allocation layer transfers; the travel cost must be rebuilt for a 0.8 m turning radius.

### Cited Findings
- **Forward camera, simulation and real:** RACER, 80x60 deg / 4.5 m in simulation and 87x58 deg on the real drones — [RACER](https://arxiv.org/pdf/2209.08533). FALCON (single drone), 80x60 deg / 5 m simulated, RealSense D435i real — [FALCON](https://arxiv.org/html/2407.00577v1) (page reader). FAEP (single drone), 80x60 deg / 4.5 m, 20 to 27 % less time than FUEL, real tests with D435 — [FAEP](https://ar5iv.labs.arxiv.org/html/2302.02293) (page reader)
- **Same sensor as the project (87x58 deg, 5 m), three drones, simulation only:** [centralized multi-UAV study 2026](https://arxiv.org/pdf/2609.40208)
- **Narrow view costs little in ranking:** MARVEL stays best at 90, 120 and 180 deg; nearest-frontier needs 414.6 m at 90 deg and 422.8 m at 180 deg, so greedy does not even profit from a wider view — [MARVEL Table II](https://arxiv.org/pdf/2502.20217)
- **Bad viewing direction creates the tail:** a learned baseline that chose poor viewing directions left small scattered frontiers and had to come back for them repeatedly — [MARVEL](https://arxiv.org/pdf/2502.20217)
- **Ground robots with RGB-D (84 deg):** TurtleBot3 teams of 3 and 6 in Gazebo. Teammates seen by the camera leave "ghost" obstacles in the map; filtering them cut total distance from 247 to 142 m and 2D overlap from 42 to 35 % with the same exploration method — [SPACE 2024](https://arxiv.org/pdf/2411.02524)
- **Seeing where you drive matters for safety:** with a 70 deg / 4.5 m sensor and hidden obstacles, a frontier planner with constant heading rate collided in all trials with 2 or 3 robots; the visibility-aware filter had none — [SEAMLiS 2026](https://arxiv.org/pdf/2607.09959) (simulation plus two small drones)
- **Car-like or Dubins:**
  - Hexagon decomposition for Dubins vehicles: smooth constant-speed paths, but the team moves TOGETHER as a formation; TurtleBots in Gazebo only — [Kan et al.](https://par.nsf.gov/servlets/purl/10181221)
  - MAexp uses the Ackermann car model, but only to compare learning algorithms in simulation; best 95 % times still fail in its large indoor map (59 to 77 % explored) — [MAexp 2024](https://arxiv.org/pdf/2404.12824)
- **How others put motion limits into the cost:** RACER adds the change of yaw to the travel cost; C2-Explorer adds a penalty for reversing the current velocity — [RACER](https://arxiv.org/pdf/2209.08533), [C2-Explorer](https://arxiv.org/pdf/2603.07699)
- **Straight-line cost is harmful indoors:** replacing driven path length by straight-line distance in the tour gave 2610 vs 2210 s and 1204 vs 1033 s (5 robots, S1 and S2); no harm in the small open world S3 — [Bayer and Faigl](https://comrob.fel.cvut.cz/papers/auro26mre.pdf)

### Inferences
- For this team a goal is a pose, not a point: position plus heading so the camera covers the frontier on arrival. Cost should be driving time of a forward/reverse curve with 0.8 m radius (Reeds-Shepp type), plus a penalty for reversing, since the camera sees nothing new while reversing.
- In a 0.9 to 1.5 m aisle a robot with 0.8 m radius cannot turn round in one move. An aisle should be ONE task (enter at one end, leave at the other), never two goals for two robots. This is an engineering inference; no paper measured it.
- Teammate removal from depth images is likely needed on real robots starting in tight formation.

### Gaps
- No measured gain for turning-radius-aware costs in team exploration was found.
- A paper on multiple nonholonomic robots with line-of-sight maintenance (University of Birmingham) exists, but its page refused access; not used.

## 3. Why is overlap worst at the start, and what cures it?

### Takeaway
From one spot all robots see the same area and share the same nearest frontiers. Measured: teams starting apart reach 95 % coverage 7 to 17 % sooner than teams starting together, and 25 % coverage up to 38 % sooner. Region partition with virtual (not real) robot positions is the best supported cure. Sector dispersion is used in practice, without a published ablation.

### Cited Findings
- **Measured penalty of a joint start** (3 drones, 87 deg camera, 5 runs, central map, no explicit coordination), minutes, joint vs separate start: police station 25 % coverage 0.78 vs 0.48, 50 % 1.55 vs 1.02, 95 % 2.96 vs 2.60; school 1.18 vs 0.95, 2.15 vs 1.98, 5.86 vs 5.35 (KAEP planner). Separate starts were 9 to 12 % faster at 95 % with this planner and 7 to 17 % with the others (calc.). Cause named by the authors: the robots map the same area in the first phase — [centralized multi-UAV study 2026, Table III](https://arxiv.org/pdf/2609.40208)
- **Voronoi on real positions fails when robots stand close.** The authors report that variants using real positions partition badly when robots start close together. Virtual centres pushed apart: 93.9 s; real positions 99.5 s (+6 %); no load weights 104.5 s (+11 %) (6 robots) — [Ding et al. 2025, Table III](https://arxiv.org/pdf/2510.24067)
- **Strict potential fields can stay stuck together:** with MMPF, real robots from one start point in some rounds never separate — [DMPF-Explore](https://arxiv.org/pdf/2407.07409)
- **Sector dispersion in a competition system:** robots leaving the common base prefer different angular sectors around it; 2 to 5 robots; 3rd place on private maps (39.91 % vs 42.64 % for 1st). No ablation of the sector rule — [OpenSpace Lab, IROS 2026 competition](https://arxiv.org/pdf/2610.01505)
- **Split at junctions:** ranking robots per corridor at crossroads spreads them using positions only (65 bytes/s per robot, against 23.5 kB/s for maps); better than no sharing, worse than methods sharing maps — [Bayer and Faigl](https://comrob.fel.cvut.cz/papers/auro26mre.pdf)
- **Early partition gives no visible gain in the first seconds, the gain comes later:** the authors see no clear advantage in the early stage; the gain appears late, because other methods leave small far-away areas behind — [Hierarchical regions 2025](https://arxiv.org/pdf/2503.12876)
- **Distance penalties misfire in corridors:** straight-line closeness cannot tell double exploration from robots that must share a passage. The closeness penalty alone helped in the forest (117.0 to 94.5 s to 95 %) but hurt in the open, urban and tunnel worlds (150.9 to 161.3, 169.4 to 179.5, 100.4 to 106.4 s), 5 robots. A stronger penalty does not steadily reduce overlap — [Jamwal et al. 2026](https://arxiv.org/pdf/2609.22726)

### Inferences
- Upper bound for the benefit of fixing the start here: roughly 7 to 17 % of the 170 to 200 s, i.e. about 10 to 35 s, because separate starts are the ideal that dispersion can only approach. The overlap benefit in the first quarter should be larger.
- Good first wave: divide the reachable unknown hall (outer boundary is known or assumed) into seven equal-work regions, give each robot one by driving time, and release robots in order of the farthest region first so nobody blocks the exit.
- Some double driving at the start is unavoidable: seven robots leaving one spot share the first metres. Count it separately in the overlap figure, otherwise the target can never reach zero.

### Gaps
- No ablation isolates "sector at start" from "no sector" in a published paper.

## 4. How should goals be re-planned while driving?

### Takeaway
Check every second whether the goal is still worth reaching, and cancel it at once when somebody already saw it: 4 to 10 % shorter path in single-robot tests, about 15 to 18 % less time in team simulations (plot). Switching to a merely better goal needs a margin. No paper gives a clean number for the best margin.

### Cited Findings
- **Re-checking the goal frontier while driving:** path 73.7 to 70.5 m (-4.4 %), 382.1 to 361.9 m (-5.3 %), 281.1 to 253.1 m (-10.0 %) (calc.), 10 runs each, against plain closest frontier; adding room-by-room preference in the many-room building gives 221.4 m (-21 %) but nothing in open space (72.9 m) — [Holz et al. 2010, Tables 1 to 3](https://www.ais.uni-bonn.de/~holz/papers/holz_2010_isr.pdf). One robot, simulation.
- **Team, replan at once when the goal is no longer a frontier vs only on arrival:** every strategy with immediate replanning, greedy included, beats the best tour strategy that replans only on arrival. Medians for the mTSP strategy in the first test world about 1580 to 1290, 1190 to 990, 1110 to 945 steps for 3, 5, 7 robots (plot) — [Faigl et al. 2014](https://comrob.fel.cvut.cz/papers/eumas14mre.pdf)
- **No need to be faster than every few steps:** replanning every 7 grid cells was not significantly different from immediate replanning, at much lower computing cost; immediate replanning mainly reduces scatter — [same](https://comrob.fel.cvut.cz/papers/eumas14mre.pdf)
- **Knowing teammates' plans in full** (global vs 15 m line-of-sight): time to 95 % 150.9 to 107.8 s open, 117.0 to 81.3 s forest, 100.4 to 79.6 s tunnel, 169.4 to 157.7 s urban = -7 to -30 % (calc.); overlap did not fall — [Jamwal et al. 2026](https://arxiv.org/pdf/2609.22726)
- **The opposite risk:** frequent goal switching causes oscillation and standstill; one ground-robot system therefore serialises goal choice and driving — [Zhang et al. 2025](https://arxiv.org/pdf/2503.17005)
- **Working recipes against flip-flop:**
  - keep the previous joint assignment unless the new score is better by a fixed margin (2 in their units), not ablated — [CoRelNav 2026](https://arxiv.org/html/2609.27720) (page reader)
  - two thresholds plus a minimum dwell time before switching, and a recovery override when progress stalls — [VORL-EXPLORE 2026](https://arxiv.org/html/2603.07973v1) (page reader)
  - a bonus for keeping the present direction — [OpenSpace Lab 2026](https://arxiv.org/pdf/2610.01505)
  - central planner re-runs only on events: subtask finished, failed, or abnormal progress; robots keep driving meanwhile, so nobody stands still during planning — [Hierarchical regions 2025](https://arxiv.org/pdf/2503.12876)
  - a check at 2 Hz that replans early when viewpoints disappear — [HEHA 2025](https://arxiv.org/html/2510.04161) (page reader)

### Inferences
- With 5 cm cells, 7 cells is 0.35 m, about 0.8 s at 0.45 m/s. The present 1 s allocator tick is already fast enough; what is missing is that it ignores DRIVING robots.
- Proposed rule set, values to be tuned offline, none taken from a paper:
  1. Goal dead (remaining unseen area visible from it below a threshold, or place reserved and seen by a teammate): cancel immediately, no margin.
  2. Goal alive: change only if the total team driving time drops by at least 20 % AND at least 3 s, and not within 5 s of the last change.
  3. Inside an aisle: never change except for safety or a dead goal, because turning back costs a long reverse.

### Gaps
- No quantified hysteresis or commitment study for exploration teams was found.
- In the 2014 paper the panels for "arrival" and "immediate" at 5 m look nearly identical to the eye; the numbers above use only its Fig. 2.

## 5. What stops the long tail (last 5 % taking half the time)?

### Takeaway
Three separate cures, all supported: visit small leftovers while passing by, keep each robot's remaining work equal, and stop by a rule instead of "no frontier left". Stopping by rule alone saved 32 to 37 % of time for under 1 % of the area.

### Cited Findings
- **Size of the problem:** in some settings up to 71 % of the time goes into the last 10 % of the area — [Luperto et al. 2024](https://arxiv.org/pdf/2406.13482) (quoting earlier work)
- **Stopping rule:** a network that judges the map finished saved 31.62 % of time on average (613 runs, 15 worlds) and 37.37 % in online runs (50 runs, 10 worlds) compared with "until no frontier is left", with less than 1 % of the area unmapped — [same](https://arxiv.org/pdf/2406.13482). Single robot, LiDAR.
- **Cause 1, choosing by information gain:** chasing the largest gain leaves small pockets. Total distance in an office: nearest 1892.5 m, information gain 2330.3 m (+23 %), "distance advantage" 1578.1 m (paper: 16 % better than nearest). Cave -11 %, maze -9 % (calc.). Distance advantage prefers a frontier that is near the robot but far from everything else, i.e. expensive to come back for — [Ericson et al. 2025, Table I](https://arxiv.org/pdf/2504.01980). One idealised robot with 360 deg sensor, perfect localisation.
- **Cause 2, no plan for the whole unknown space:** all four earlier planners show the long-tail effect at 98 % coverage, blamed on missing global guidance and unequal loads — [Ding et al. 2025](https://arxiv.org/pdf/2510.24067). Adding a coverage tour over all unknown regions cut one drone's time 103.7 to 86.7 s and 120.7 to 96.9 s = -16 / -20 % and path -20 % (calc.) — [RACER Table II](https://arxiv.org/pdf/2209.08533)
- FALCON (tour over connected unknown regions, one camera drone) was 13.81 to 29.67 % faster than the runner-up; without the connectivity graph 23.8 % slower, with plain grid cells 7.2 % slower — [FALCON 2024](https://arxiv.org/html/2407.00577v1) (page reader)
- **Collect leftovers on the way:** a leftover is a frontier cluster surrounded by free space or with only one neighbour. Robots switch to "Collector" when enough leftovers are near, then back to "Explorer". One robot in forests: 665 vs 1114 s, 613 vs 1130 s against FUEL — [Bartolomei et al. 2023 preprint, Table I](https://arxiv.org/pdf/2301.08537). **Caution:** the gain came with higher flying speed (1.2 to 1.3 vs 0.7 m/s) and usually LONGER paths (861 vs 758 m). With two robots it did not consistently beat a simple equal map split (786 vs 754 s, 804 vs 706 s in dense forests) — [same, Table II](https://arxiv.org/pdf/2301.08537). The journal abstract claims up to 30 % faster than the state of the art — [ETH record](https://research-collection.ethz.ch/handle/20.500.11850/620637)
- **Last phase, many robots, few frontiers:** with hard clusters several drones end up going to the same last viewpoints. Soft clustering cut time by about 14 % on average (FAME), path 312 to 270 m, path crossings 108 to 54 in one example with 4 drones — [Lewis Devassy et al. 2026](https://arxiv.org/pdf/2604.03042)
- Coverage planners clear small holes at once with a local tour so the robot does not return later — [C* 2025](https://arxiv.org/html/2505.13782v1) (figures only, no numbers extracted; lab test on one robot)

### Inferences
- The project reaches 95 % at 170 to 200 s and ends at 400 to 560 s, so more than half of the mission lies after 95 %. **This is the largest single block of time, larger than anything a better allocator can save before 95 %.** First split that block by cause from the logs (repeated looks at the same place, driving to far leftovers, waiting robots, return trip, other tasks).
- "Give up after repeated looks" is the slow form of a stopping rule: each failed look costs a drive. Better to test BEFORE driving whether any reachable pose can see the unknown cells (ray cast in the current map, robot footprint and 0.8 m radius respected). If none can, drop the place at zero cost.
- Suggested stop: end when every remaining place is either unseeable, or smaller than a set area, or its gain per second of driving is below a limit; and stop robots individually so they do not crowd the last spots.

### Gaps
- No tail study with several car-like camera robots. The size of the gain here is unknown until the project's logs are broken down.

## 6. How is it kept robust: failure, radio loss, drift?

### Takeaway
A central planner is fine inside one hall if every assignment has an expiry time and robots carry a queue of work. Drift is the most dangerous: above about 1.5 % of distance driven, sharing positions made a team slower than not cooperating at all.

### Cited Findings
- **Radio range needed:** a range of 30 % of the building's diameter gave the same time as unlimited range — [Burgard et al. 2005](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/burgard05tro.pdf) (1 to 5 robots, simulation)
- **Cost of short range:** RACER with 5 m instead of unlimited: 38.5 to 46.4 s and 35.8 to 47.3 s = +21 / +32 % (calc.); it stays the fastest of the decentralised methods at every range (46.4 vs 60.2 and 62.3 s; 47.3 vs 55.9 and 57.7 s) — [RACER Table III](https://arxiv.org/pdf/2209.08533). C2-Explorer: unlimited range saves 30.2 % over 5 m — [C2-Explorer](https://arxiv.org/pdf/2603.07699)
- **Fixed regions protect against radio loss:** because cells do not overlap, a robot stays out of others' cells even without radio — [RACER](https://arxiv.org/pdf/2209.08533)
- **Safe hand-over:** proposal, commit, finalize, with version stamps, limited retries, and roll-back to the last agreed assignment on time-out — [C2-Explorer](https://arxiv.org/pdf/2603.07699)
- **Real radio loss:** three quadrupeds explored about 100x85 m in 575 s while about 75 % of packets were lost, sharing only positions at 1 Hz — [Bayer and Faigl](https://comrob.fel.cvut.cz/papers/auro26mre.pdf)
- **Robot failure:** one of three robots switched off after 50 to 70 % of the exploration; teammates re-explored and recovered about 10 % (sd 4.25 %) of the map that would have been lost. Real test on two TurtleBots in 70 m2. With one slowed robot, adaptive sharing ended 34 % earlier — [WiSER-X 2024/25](https://arxiv.org/pdf/2412.19876)
- **Failure detection in a central design:** the centre replans on failed subtask or abnormal progress — [Hierarchical regions 2025](https://arxiv.org/pdf/2503.12876). Old teammate data are deleted after an expiry time — [two-level UGV framework](https://arxiv.org/html/2307.02417v2) (page reader; no numbers)
- **Unequal robots:** two slow robots added to three fast ones helped most methods, but one rank-based method got slower than with three robots alone, because it assumed equal speed — [Bayer and Faigl](https://comrob.fel.cvut.cz/papers/auro26mre.pdf)
- **Drift:** simulated 0 to 2.5 % of driven distance; time rises above 0.5 %; above 1.5 % position-sharing teams are worse than independent robots. Methods sharing maps were NOT tested, and the authors expect inconsistent merged maps — [same](https://comrob.fel.cvut.cz/papers/auro26mre.pdf). MR-DTG states that localisation noise is not considered — [MR-DTG](https://arxiv.org/pdf/2408.05808)

### Inferences
- 30 % of the diagonal is about 10 m (warehouse) to 11 m (factory), so "good wireless in the hall" is sufficient.
- With 0.9 m aisles, a position error near 0.45 m can put a robot in the wrong aisle on the shared map. A robot driving 90 m (200 s at 0.45 m/s) reaches that at 0.5 % drift. Real robots therefore need map-based correction, not odometry alone. Known start poses remove only the initial error.
- Each robot should hold its region and tour locally, continue if the centre is silent, and have its region released after a time-out without progress.

### Gaps
- No quantified study of drift against overlap for teams that share occupancy maps.
