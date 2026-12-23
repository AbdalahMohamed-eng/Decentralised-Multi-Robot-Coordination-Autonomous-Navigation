# Related work: team organisation in collaborative 2D LiDAR mapping (task 11.1)

**First draft, 2026-12-16.** Not a systematic review: it comes from web searches and the pages they led to, without a
database search (IEEE Xplore, Scopus) or citation chasing.

**Research question under review:** how does team organisation (convoy, sub-teams, fully dispersed; *n* robots in *k*
teams) affect mapping speed, accuracy and safety for up to 7 car-like robots in a simulated factory?

**How well each source was checked**

| Mark | Meaning |
|---|---|
| **[R]** | Text read, in full or in the relevant sections |
| **[A]** | Abstract only |
| **[S]** | Seen only as a search result (title and excerpt) |
| *unverified* | From memory or second-hand; check before citing |

Before citing any **[A]** or **[S]** item in the thesis, read it.

## Bottom line

- **Speed is largely answered.** Spreading a team over different frontiers is faster than not coordinating it, and
  keeping robots together is not expected to save much time.
- **Accuracy is partly answered.** Staying together helps when robots measure each other. Without such measurements I
  found no reason why a convoy should map more accurately.
- **The general idea of comparing team organisations for mapping is not new** (Nieto-Granda et al.). That paper is the
  closest prior work and **has not been read yet**.
- **The open part I can defend:** speed, accuracy *and safety* together, for car-like robots in narrow aisles. I found no
  study of it. The question should be narrowed to that (section 7).

## 1. Multi-robot 2D LiDAR SLAM and map merging

**Surveys.** Saeedi et al. review multi-robot SLAM in general ([J. Field Robotics 2016][saeedi]) **[S]**. A later survey
covers collaborative SLAM research ([arXiv 2108.08325][cslam]) **[S]**. A review of map-merging methods by map type
exists ([PMC7730201][mergerev]) **[S]**. Wang et al. survey multi-robot cooperative exploration, including mapping,
planning and communication ([arXiv 2503.07278][wang]) **[R, partly]**.

**Merging occupancy grids without known poses.** Birk and Carpin search for the transform that best overlaps two grids
and report merging maps from up to six robots ([Proc. IEEE 2006][birk]) **[S]**. Carpin later gives a faster,
non-iterative method that returns weighted candidate transforms ([Autonomous Robots 2008][carpin]) **[S]**.
Feature-based alignment (RANSAC, ICP) is another route ([Sensors, PMC10055820][featmerge]) **[S]**.

**Joint estimation.** Howard extends particle-filter SLAM to several robots ([IJRR 2006][howard]) **[S]**. Fox et al.
let robots explore independently until their relative position is verified, then share a map and coordinate
([Proc. IEEE 2006][fox]) **[S]**. Recent decentralised systems such as [Swarm-SLAM][swarm] mostly target 3D or visual
sensing **[S]**.

**What this means here.** Simulation can give every robot its start pose, which removes the hard part of merging. That
is a fair simplification if stated. It also means merge robustness is not a contribution of this study.

## 2. Exploration and frontier allocation

- **Frontier exploration** (drive to the boundary between known free and unknown space) goes back to Yamauchi (1997);
  cited here through [Wang et al.][wang], original not opened.
- **Coordinated assignment.** Burgard et al. discount a frontier's value once another robot is sent near it
  ([IEEE T-RO 2005][burgard]) **[R]**. Simmons et al. coordinate through bids ([AAAI 2000][simmons]) **[S]**.
- **Market-based allocation** trades information gain against travel cost and tolerates robots joining or dropping out
  ([Zlot et al., ICRA 2002][zlot]) **[S]**.
- **One-to-one optimal assignment** (Hungarian method) on travel cost is a standard strong baseline
  ([Faigl et al., IROS 2012][faigl12]; [benchmark of frontier strategies][faigl15]) **[S]**.

## 3. Team size, organisation and communication

This is the section that decides novelty.

### Team size

- Burgard et al. simulate up to 20 robots and model interference (robots close to each other move slower). Coordinated
  teams finish significantly sooner than uncoordinated ones, with 45 runs per setting **[R]**.
- Interference studies report that productivity stops rising, then falls, beyond a group size that depends on the
  coordination method ([Kaminka group, AAMAS workshop 2004][kaminka]) **[S]**.
- In a 2026 preprint with 5, 8 and 12 robots, uncoordinated planning at 12 robots was competitive on coverage time in
  branched maps, apparently because the geometry already separates the robots
  ([Jamwal et al.][ppi], 10 runs per case) **[R]**. So the value of organisation can depend on layout and density.

### Keeping robots together

- Rekleitis et al. keep a pair in view of each other: one moves while the other watches it, which cuts odometry error
  sharply ([IJCAI 1997][rek97]; [IROS 2001][rek01]) **[R, partly]**. Kurazume's cooperative positioning does the same
  with groups that take turns as landmarks ([ICRA 1994][kurazume]) **[S]**.
- Burgard et al. comment on that line of work: it can reduce odometry error a lot, but it does not distribute the robots,
  so a significant time saving should not be expected **[R]**. This is close to the convoy-versus-dispersed trade-off,
  stated in 2005 (as an argument, not an experiment).
- In all these cases the accuracy gain comes from **robots measuring each other**, not from mere proximity.

### Comparing organisations for mapping: the closest prior work

Nieto-Granda, Rogers and Christensen, *Coordination strategies for multi-robot exploration and mapping*
([IJRR 2014][nieto]; conference version [ISER 2012][rogers]) **[A]**:

- studies how to coordinate and allocate a team for mapping;
- notes that robots can interfere and reduce mapping performance as the team grows;
- reports that good coordination lets large teams map faster and more accurately;
- uses simulation and up to nine real platforms.

The journal page refused automated access and the conference page carries no text, so the strategies and numbers are
**unknown here**. From memory, ***unverified***: it compares strategies such as *Reserve* (spare robots are sent out when a branch appears) and
*Divide and Conquer* (the group travels together and splits at branches). One search excerpt of a citing page mentions
divide and conquer as preferable. If the memory is right, those strategies are close to "convoy that splits into
sub-teams", and this paper already answers a large part of the question, at least for speed. **Reading it is the
first thing to do.**

### Communication

- Burgard et al. apply coordination inside each group that can currently communicate. In their tests (1–5 robots) a range
  of about 30 % of the map's largest distance performed like unlimited communication; near zero range, coordination
  stopped helping **[R]**.
- Jamwal et al. find that relaying teammates' plans over several hops can help, that the benefit depends on layout and
  team size, and that combining two helpful mechanisms can be worse than either **[R]**.
- Exploration under restricted communication is a field of its own
  ([Amigoni et al., survey 2017][amigoni]) **[S]**.

This study can assume perfect communication and say so. Adding communication limits would open a second large question.

### Related recent work that does not answer the question

- Self-organising exploration teams with LLM goal selection, simulated with 15 robots and up to hundreds in the abstract
  ([Kawashima et al. 2026][llm]) **[R, partly]**. It does not compare organisations as a factor.
- Multi-robot active SLAM trades exploration efficiency for localisation accuracy, tested with three robots
  ([arXiv 2403.04021][em]) **[R, partly]**. It shows that speed and accuracy must be reported together.

## 4. Car-like and non-holonomic exploration

- A frontier explorer for unmanned ground vehicles scores goals with Reeds-Shepp path cost
  ([Beijing Institute of Technology][bit]) **[S]**, single vehicle as far as the excerpt shows.
- A hierarchical exploration framework applied to a car-like robot
  ([ISA Transactions][hier]) **[S]**, single robot.
- [MAexp][maexp], a learning platform for multi-agent exploration, includes an Ackermann vehicle model **[S]**.
- Multi-robot work with bounded turning radius that I found is mostly coverage of **known** areas
  ([Dubins coverage][dubins]) **[S]**.
- In ROS 2, Nav2's [Smac Hybrid-A*][smac] planner is intended for Ackermann and other car-like robots **[S]**, and the
  maintainers recommend it for them ([Nav2 algorithm survey][nav2survey]) **[S]**.

I found **no study of multi-robot frontier mapping with car-like robots that varies team organisation**. This is an
absence in a limited search, not proof. "Car-like" alone is a thin contribution: it matters only if turning radius and
narrow aisles change *which organisation is best*.

## 5. Map-quality metrics and benchmarks

| Aspect | Metric | Source |
|---|---|---|
| Speed | Time to 90 % and to 99 % coverage | [Explore-Bench][bench] **[R]** |
| Speed, cost | Exploration time; summed distance; area gained per metre driven | [Yan et al. 2015][yan] **[R]** |
| Cooperation | Overlap ratio; load balance (spread of area explored per robot) | [Explore-Bench][bench] **[R]** |
| Map vs ground truth | Completeness; quality as (explored area − error area) / true area | [Yan et al. 2015][yan] **[R]** |
| Map structure | Matched topology graphs (coverage, accuracy, consistency) | [Schwertfeger and Birk][topo] **[S]** |
| Map without ground truth | Occupied/free cell ratio; corner count; enclosed-area count | [Filatov et al.][filatov] **[R]** |
| Trajectory | Absolute trajectory error (ATE); relative pose error (RPE) | [Sturm et al. 2012][sturm] **[S]** |
| Trajectory | Error on relative pose relations, no global frame needed | [Kümmerle et al. 2009][kummerle] **[S]** |

**Benchmarks.** Explore-Bench offers data sets and a three-level platform (grid simulator, Gazebo, real testbed). Its
multi-robot tests use **two** TurtleBot3-class robots, so it does not cover team organisation at this scale **[R]**.

**Safety.** Neither Yan et al.'s five metrics nor Explore-Bench's set includes a safety measure **[R]**. The study must
define its own, and fix them before running. Proposal (mine, not from the literature): collisions per run; minimum
body-to-body clearance; time below a clearance threshold; deadlock count and duration; runs needing intervention.

**What the project's measurement scripts already report** (`mapping_dev/measure`, function and field names checked, not run):
time to 90 % coverage, wall precision and recall, free-space IoU, position RMSE, path length, minimum gap between
robots, collisions and close passes. Against the tables above, I did not see time to 99 %, overlap ratio, load balance,
relative pose error or deadlock measures.

## 6. ROS 2 tools and their Humble status

Checked 2026-12-16. Humble reaches end of life in **May 2027** ([REP 2000][rep]) **[R]**.

| Tool | Humble status | Limits that matter here |
|---|---|---|
| [SLAM Toolbox][st] ([paper][stpaper]) **[R]** | Released, 2.6.10 ([index][stindex], [rosdistro][rosdistro]) | Online mapping is per robot. `merge_maps_kinematic` merges saved maps placed by hand in RViz |
| [SLAM Toolbox decentralised multi-robot][stmulti] **[R]** | **Not in Humble**: documented on the `ros2` development branch; no doc or node on the `humble` branch | Needs roughly known start poses, a shared global odometry frame, one DDS domain; one laser per instance |
| Cartographer, `cartographer_ros` | Released, 2.0.9004 / 2.0.9002 ([rosdistro][rosdistro]) **[R]** | The 2021 SLAM Toolbox paper says Google stopped maintaining Cartographer |
| RTAB-Map (`rtabmap_ros`) | Released, 0.23.13 ([rosdistro][rosdistro]) **[R]** | Heavier; not needed for 2D LiDAR only |
| [m-explore-ros2][mexplore] (explore_lite + map merge) **[R]** | **Source only**, not in rosdistro; targets Humble and newer | Map merge demo needs `slam_gmapping`; SLAM Toolbox only on an experimental branch; unknown-pose merging works better with starts within about 3 m |
| [Roadmap Explorer][roadmap] **[R, partly]** | Released, 1.0.0 ([rosdistro][rosdistro]); README says tested on Humble | No multi-robot coordination seen in the part read |
| [frontier_exploration_ros2][fer] **[R, partly]** | Source only; supports Humble | One explorer per namespace; no coordination between robots described |
| Nav2 | Released, 1.1.20 ([rosdistro][rosdistro]) **[R]**; includes [Smac Hybrid-A*][smac] | Planning and control only |

**Consequence:** I found no released Humble package that does team-level frontier allocation or automatic online merging
for several SLAM Toolbox instances. Expect to write both, and keep them identical across all organisations.

## 7. Verdict

### Already answered

1. More coordinated robots explore faster, with diminishing returns and interference.
2. Sending robots to different frontiers beats letting each pick the nearest one.
3. Robots that stay together and observe each other reduce odometry error, without much gain in coverage time.
4. Coordination strategy changes mapping speed and accuracy in larger teams (Nieto-Granda et al., details unread).

A thesis framed as "which organisation is faster: convoy or dispersed?" would mostly confirm known results.

### The gap

Not found in this search:

- speed, accuracy **and safety** reported together as a function of *k* for a fixed *n*;
- the same for **car-like** robots, where turning and passing in aisles are restricted;
- how aisle width or layout changes the best *k*.

The safety and non-holonomic parts are the strongest. Confidence is **moderate at most** until the Nieto-Granda paper
and the papers citing it have been read.

### Sharpen the question

Proposed wording:

> For a fleet of *n* ≤ 7 car-like robots mapping a rack-aisle factory with 2D LiDAR, how does the number of teams *k*
> trade coverage time against map error and safety events, and does the best *k* change with aisle width and layout?

Points to settle before running anything:

1. **Say how accuracy could differ.** If each robot runs its own SLAM and grids are overlaid at known start poses, a
   convoy adds no measurement that corrects drift. My expectation is then that it is slower and no more accurate, and
   overlapping drifted scans may even thicken walls. Either add inter-robot constraints, or state this as the hypothesis.
   I did not check how the project merges maps now.
2. **Change only the organisation.** Same SLAM, merger, goal allocator and safety layer for every *k*; a team is the unit
   that receives a goal. Otherwise the result measures controller quality.
3. **Include fair baselines:** one robot; dispersed without coordination; dispersed with optimal assignment.
4. **Vary layout**, since section 3 suggests geometry can hide or exaggerate the effect.
5. **Budget repetitions.** Studies above report 5 to 50 runs per case. A small pilot should set the number here.
6. **State the limits:** simulation only, perfect communication, known start poses. No claim about physical safety.

### Next actions

1. Get the full text of Nieto-Granda et al. 2014 through a library, and check the papers that cite it.
2. Read Fox et al. 2006 and the Amigoni survey, both seen only as excerpts.
3. Repeat the gap search in IEEE Xplore and Scopus before claiming novelty.

[saeedi]: https://dblp.org/rec/journals/jfr/GTSL16
[cslam]: https://arxiv.org/pdf/2108.08325
[mergerev]: https://www.ncbi.nlm.nih.gov/pmc/articles/PMC7730201/
[wang]: https://arxiv.org/abs/2503.07278
[birk]: https://robotics.ucmerced.edu/sites/robotics.ucmerced.edu/files/page/documents/pro2006.pdf
[carpin]: https://robotics.ucmerced.edu/sites/robotics.ucmerced.edu/files/page/documents/ar2008.pdf
[featmerge]: https://pmc.ncbi.nlm.nih.gov/articles/PMC10055820/
[howard]: https://robotics.usc.edu/publications/514
[fox]: https://rse-lab.cs.washington.edu/papers/multi-exploration-ieee-06.pdf
[swarm]: https://arxiv.org/pdf/2301.06230
[burgard]: https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/burgard05tro.pdf
[simmons]: https://cdn.aaai.org/AAAI/2000/AAAI00-131.pdf
[zlot]: https://ri.cmu.edu/publications/multi-robot-exploration-controlled-by-a-market-economy
[faigl12]: https://imr.ciirc.cvut.cz/uploads/Papers-pdfs/Faigl12iros.pdf
[faigl15]: https://imr.ciirc.cvut.cz/uploads/Papers-pdfs/Faigl15ecmr.pdf
[kaminka]: https://u.cs.biu.ac.il/~kaminkg/publications/papers/avi-aamas04-teamws.pdf
[ppi]: https://arxiv.org/pdf/2609.22726
[rek97]: https://www.cim.mcgill.ca/~mrl/pubs/yiannis/ijcai97.pdf
[rek01]: https://cim.mcgill.ca/~simra/publications/iros01.pdf
[kurazume]: https://robotics.ait.kyushu-u.ac.jp/kurazume/en/papers/ICRA94.pdf
[nieto]: https://journals.sagepub.com/doi/10.1177/0278364913515309
[rogers]: https://hichristensen.com/publication/rogers-12-coord/
[amigoni]: https://re.public.polimi.it/bitstream/11311/1046659/1/ismultirobot.pdf
[llm]: https://arxiv.org/pdf/2603.04762
[em]: https://arxiv.org/abs/2403.04021
[bit]: https://pure.bit.edu.cn/en/publications/unmanned-vehicle-unknown-environment-exploration-algorithm-based-/
[hier]: https://www.sciencedirect.com/science/article/abs/pii/S0019057822004517
[maexp]: https://arxiv.org/pdf/2404.12824
[dubins]: https://pmc.ncbi.nlm.nih.gov/articles/PMC10007483/
[smac]: https://index.ros.org/p/nav2_smac_planner/
[nav2survey]: https://arxiv.org/pdf/2307.15236
[bench]: https://arxiv.org/html/2202.11931
[yan]: https://yzrobot.github.io/publications/yz15iros.pdf
[topo]: https://link.springer.com/doi/10.1007/s10514-015-9493-5
[filatov]: https://arxiv.org/abs/1708.02354
[sturm]: https://cvai.cit.tum.de/_media/spezial/bib/sturm12iros.pdf
[kummerle]: https://gki.informatik.uni-freiburg.de/papers/kuemmerle_et_al_auro09.pdf
[rep]: https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-2000.rst
[st]: https://github.com/SteveMacenski/slam_toolbox
[stpaper]: https://joss.theoj.org/papers/10.21105/joss.02783
[stindex]: https://index.ros.org/p/slam_toolbox/
[rosdistro]: https://raw.githubusercontent.com/ros/rosdistro/master/humble/distribution.yaml
[stmulti]: https://raw.githubusercontent.com/SteveMacenski/slam_toolbox/ros2/docs/decentralized_multi_robot_slam.md
[mexplore]: https://github.com/robo-friends/m-explore-ros2
[roadmap]: https://github.com/suchetanrs/roadmap-explorer
[fer]: https://github.com/mertgulerx/frontier_exploration_ros2
