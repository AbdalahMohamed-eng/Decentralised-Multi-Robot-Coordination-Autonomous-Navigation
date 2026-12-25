# Photographing a building with a robot team: how few photos, how little extra driving

Written 2026-12-25. Web research only: no simulation was run and no project code was read or changed.

How to read the marks:
- **[text]** = I read the number in the paper's or datasheet's own text or table.
- **[extract]** = the page was opened through a fetch tool that extracts answers; the number comes from that extraction, not from my own reading of the page. Check it once before it goes into a thesis.
- **[calc]** = my own arithmetic from cited numbers or from the camera data in the assignment. Not a published result.
- **[estimate]** = my judgement. Not measured by anyone.

Papers with a number of 2026 on arXiv are recent preprints; peer review was not checked.

## 1. How many views per surface are really needed, and what overlap?

### Takeaway
When depth is measured, one good view (near, not too slanted) carries the shape; the second view mainly buys colour quality, outlier removal and a link between photos. I found no paper that tests exactly "1 view against 2 views per surface" with RGB-D fusion, so this is an inference from several results, not a quoted fact. Single-image depth networks are about 12 % wrong in scale on their own and 4 to 6 % when an outside source fixes the scale, and a second photo does not repair that; the 2D map does.

### Cited Findings
**Measured depth replaces views**
- Adding sensor depth and normals to Gaussian splatting raised mesh F-score from 0.5835 to 0.9243 on MuSHRoom (6 rooms, same photos; baseline Splatfacto without depth) and from 0.1790 to 0.7658 on ScanNet++. PSNR barely moved: 24.44 to 24.58 dB. So depth fixes shape, not colour. [extract] — [DN-Splatter, 2024, WACV 2025](https://arxiv.org/html/2403.17822)
- Whole rooms were rebuilt from 18 to 20 photos (ScanNet) and 24 to 36 photos (Matterport3D) when depth was supplied as a prior: PSNR 20.96 against 19.03 dB and depth error 0.236 against 1.163 m (ScanNet, against plain NeRF); 18.33 against 15.24 dB and 0.114 against 1.362 m (Matterport3D). [extract] — [Dense Depth Priors, CVPR 2022](https://ar5iv.labs.arxiv.org/html/2112.03288)
- In those same photo sets every surface had to be seen at least once, but 22 % of the pixels (ScanNet) and 25 % (Matterport3D) were seen by **no other** photo, 31 % and 45 % by one other, 47 % and 30 % by two or more. Test views overlapped their best training view by about 66 to 67 %. [extract] — [Dense Depth Priors](https://ar5iv.labs.arxiv.org/html/2112.03288)
- Sparse indoor surface reconstruction from colour only: 15 to 20 photos per ScanNet scene give F-score 0.647; 10 photos per Replica room give 0.825. [extract] — [Sparis, 2025](https://arxiv.org/html/2501.01196v1)

**More views stop helping, and can hurt when poses are imperfect**
- Surf3R on Replica: F1 rises 12.29, 22.88, 41.92 for 10, 30, 50 views, then falls to 40.47 (70) and 39.37 (100). The authors blame accumulated pose errors. [extract] — [Surf3R, 2025](https://arxiv.org/html/2508.04508)
- NeuralRecon tried 5, 7, 9 and 11 key frames per fragment; 9 was best (F-score 0.516). Its key frames need more than 0.1 m of movement **and** more than 15 degrees of turn. [extract] — [NeuralRecon, CVPR 2021](https://ar5iv.labs.arxiv.org/html/2104.00681)

**Overlap needed by multi-view networks**
- Aerial blocks of 38 photos, overlap cut from 70 to 10 %. Share of photos that got a pose: DUSt3R, MASt3R and VGGT 100 % at every level; COLMAP (high resolution) 85, 61, 85, 85, 51 % at 70, 55, 40, 25, 10 %. [text] — [Wu et al., 2025](https://arxiv.org/pdf/2507.14798v2)
- The same table hides a warning: only 10, 6, 0, 0, 0 % of the VGGT poses and 0 % of the DUSt3R and MASt3R poses pass the authors' inlier limit (values in brackets); COLMAP keeps 64, 53, 35, 22, 11 %. "100 % registered" does not mean "accurate". [text] — [Wu et al.](https://arxiv.org/pdf/2507.14798v2)
- Dataset 1, completeness at 10 % overlap: VGGT 58.59 %, MASt3R 52.97 %, COLMAP 8.12 %. Accuracy at 70 %: COLMAP 0.086 m, MASt3R 0.433 m, VGGT 0.542 m. [text] — [Wu et al.](https://arxiv.org/pdf/2507.14798v2)
- VGGT against its predecessors (10 random photos, camera pose AUC@30): RealEstate10K 85.3, MASt3R 76.4, DUSt3R 67.7. ETH3D point error 0.677 against 0.826 (MASt3R) and 1.005 (DUSt3R). The authors show one two-photo case without overlap that works; it is a single picture, not a statistic. [extract] — [VGGT, CVPR 2025](https://arxiv.org/html/2503.11651v1)

**Single-image metric depth**
- Independent test on an embedded computer (Jetson AGX Orin, 10 Middlebury indoor scenes, range 1.3 to 7.6 m, true focal length given): best single-image models 11.98 % (Depth Pro, 803 ms) and 12.34 % error (Depth Anything 3 Metric-L, 33 ms). With the scale supplied by an oracle: 5.97 % (Depth Anything 3), 3.90 % (UniDepth V2-B), 3.78 % (MoGe-2-L). Stereo on the same scenes: 0.33 to 1.18 %. [text] — [Which Depth Estimator for Jetson AGX Orin?, 2026](https://arxiv.org/pdf/2610.27199)
- The same study: larger input images do not help, because the remaining error is a smooth mistake in "scale, tilt and curvature". [text] — [same](https://arxiv.org/pdf/2610.27199)
- Authors' own benchmark, AbsRel on NYUv2 / SUN-RGBD (indoor): Depth Anything 3 metric 0.070 / 0.105, UniDepthV2 0.064 / 0.111, Metric3D v2 0.067 / 0.132, Depth Pro 0.093 / 0.126. [extract] — [Depth Anything 3, 2025](https://arxiv.org/html/2511.10647v1)

### Inferences
- **Rule for measured depth [estimate]:** 1 view is enough where distance is at most about 2.5 to 3 m and slant at most about 60 degrees; ask for 2 views only on the rest. The "2 photos everywhere" rule is a colour-only photogrammetry habit.
- **Rule for the photo graph:** each photo should share about a third or more of its view with one other photo, so that poses can be refined and multi-view networks stay connected. Below 40 % the inlier shares above collapse. The one-third figure is an [estimate] from that table.
- **For the variant "single-photo depth plus 2D map":** 12 % error at 4 m is about 0.5 m, 4 to 6 % is 0.16 to 0.24 m [calc]. The 2D map is the scale oracle. Effort belongs in the fit (scale and tilt per photo), not in more photos.

### Gaps
- No controlled test found of 1 against 2 against 3 views per surface with RGB-D TSDF fusion. A cheap way to settle it: take one finished run, thin the photos to 1 view and 2 views per piece, build both models, compare completeness. That needs no new simulation.
- No published overlap test of these networks for ground robots indoors; the overlap data is aerial, looking straight down.

## 2. Which selection methods are proven, and what reduction at what loss?

### Takeaway
Greedy coverage selection is the proven, simple choice. It carries a guarantee, and published planners that merge weak viewpoints into strong ones need about half the viewpoints at higher coverage. Choosing during the drive costs only about 5 to 10 % more viewpoints than choosing with the full map, so an online rule plus one thinning step afterwards gets nearly everything.

### Cited Findings
**Guarantees**
- Greedy set cover uses at most H(n) ≤ ln n + 1 times the minimum number of sets, and no polynomial method can do essentially better unless P = NP. [extract] — [Set cover problem, with primary references Chvátal 1979, Feige 1998, Dinur and Steurer 2014](https://en.wikipedia.org/wiki/Set_cover_problem)
- For a fixed budget of k photos, greedy selection on a monotone submodular score reaches at least 1 − 1/e, about 0.63, of the best possible score. [extract] — [Submodular keyframe selection, 2024](https://arxiv.org/html/2410.05576)

**Measured reductions**

| Method | Reduction | Effect on quality | Baseline | Mark |
|---|---|---|---|---|
| [FC-Planner, ICRA 2024](https://arxiv.org/html/2309.13882v3) | 210 against 446, 111 against 228, 185 against 369 viewpoints (−53, −51, −50 %) | coverage **higher**: 97.5 against 87.3, 99.7 against 97.4, 94.0 against 89.3 % | HCPP planner | [extract], percent [calc] |
| [Diversity-driven subset, 2024](https://arxiv.org/html/2409.07098v2) | 10 % of about 2,250 frames kept | +0.2 dB PSNR against all frames; 20 % kept: +0.6 dB. Same 30,000 training steps, so the full set is under-trained | full set, 3DGS, kitchen-1 | [extract] |
| [Submodular keyframes, 2024](https://arxiv.org/html/2410.05576) | 80 % fewer key frames, 64 % less memory | "comparable" accuracy | DLIOM (LiDAR) | [extract] |
| [Same, map summary](https://arxiv.org/html/2410.05576) | 527 to 300 key frames, 186 to 110 MB | similar visual detail | full map | [extract] |
| [Skeletal graphs, CVPR 2008](https://www.cs.cornell.edu/~snavely/projects/skeletalset) | 579 to 101, 1,130 to 298, 2,973 to 277 photos (−83, −74, −91 %) | only for the solving step: the other photos are added back afterwards | full photo graph | [extract], percent [calc] |
| [Adaptive key frames, 2025](https://arxiv.org/html/2510.23928v3) | about 95 % of video frames dropped on 7-Scenes | accuracy 0.0292 against 0.0314 m, completeness 0.0190 against 0.0206 m | fixed interval at the same drop rate, Spann3R | [extract] |

**When smart selection helps and when it does not**
- On smooth video paths (Replica, 5 % kept) the best method is level with plain even spacing: 40.46 against 40.38 dB (office-2). On irregular paths with revisits (IndoorTraj) it wins by about 1.46 dB on average. [extract] — [Diversity-driven subset](https://arxiv.org/html/2409.07098v2)
- Position distance alone was the strongest single criterion; adding viewing angle came within about 0.2 dB of the full method, which also uses image content. [extract] — [same](https://arxiv.org/html/2409.07098v2)
- Adaptive selection is not always better: on NRGBD and DTU the results are mixed. [extract] — [Adaptive key frames](https://arxiv.org/html/2510.23928v3)

**Online against after the fact**
- SOAR generates viewpoints while exploring: 152 against 145 and 114 against 104 for the same method with the full map (+5 and +10 % [calc]); coverage 96.1 against 96.5 and 98.2 against 98.8 %. [extract] — [SOAR, IROS 2024](https://arxiv.org/html/2409.02738v1)
- A one-pass streaming selection took 0.67 to 0.69 s where step-by-step greedy took 1.94 and 7.06 s on the same maps. [extract] — [Submodular keyframes](https://arxiv.org/html/2410.05576)

**A warning about the opposite case**
- "Optimized views" for aerial photogrammetry took **more** photos, 4,030 against 3,620, and raised mesh completeness at 0.1 m from 30.36 to 43.98 %. Optimising for quality does not automatically mean fewer photos. [extract] — [Li et al., 2022](https://ar5iv.labs.arxiv.org/html/2206.12216)
- Its removal rule is reusable: remove the most redundant photo, and undo the removal if any surface point falls under its quality threshold. [extract] — [same](https://ar5iv.labs.arxiv.org/html/2206.12216)

### Inferences
- **The present trigger is too easy to satisfy [calc].** Three pieces are 0.75 m. A frontal photo at 2.5 m is 4.7 m wide, at 3 m 5.7 m wide. A photo is therefore accepted when only about 13 to 16 % of its width is new.
- **Rough lower bound [calc].** Photos ≈ views per piece × outline length ÷ (4.75 m × efficiency). For 200 m of outline at 60 % efficiency: about 140 photos with 2 views per piece, about 70 with 1 view. For 400 m: about 280 and 140. The real outline lengths were not given to me; put them in to see how far 198 to 251 and 450 to 500 are from the bound.
- **Best practice:** keep the online rule for steering the robots, but choose the delivered set afterwards with greedy cover followed by the "remove the most redundant, undo if a piece fails" pass. Pieces covered before stay covered, so completeness by the project's own measure cannot drop.

### Gaps
- No paper found that reports photo count against RGB-D mesh completeness for a ground-robot team.
- The CVPR 2026 paper on coverage-based camera selection (Chen et al.) looked directly relevant, but its full text could not be opened, so it is not used.

## 3. Explore and reconstruct in one go: what is saved against two passes?

### Takeaway
The one direct comparison I found for a team, SOAR, finishes 24 to 31 % sooner than explore-then-photograph with better models. A second result matters as much: exploration alone with a suitably tilted camera already reached recall 0.88 to 0.93, and the extra quality driving roughly doubled the path for 3 to 4 points more. No planner found was made for car-like robots.

### Cited Findings
**One pass against two**

| Comparison | Time | Path | Quality | Mark |
|---|---|---|---|---|
| [SOAR](https://arxiv.org/html/2409.02738v1) (1 LiDAR explorer + 3 camera drones) against Multi-EE (4 camera drones, explore then photograph) | 196.2 against 257.2 s (−24 %); 166.4 against 240.7 s (−31 %) | 772.8 against 830.4 m; 724.5 against 762.8 m (−7, −5 %) | F-score 93.2 against 85.2; 90.1 against 87.9 | [extract], percent [calc] |
| [SOAR](https://arxiv.org/html/2409.02738v1) against SSearchers (every drone explores and photographs) | 196.2 against 242.5 s; 166.4 against 198.7 s (−19, −16 %) | 772.8 against 791.2 m; 724.5 against 700.4 m | F-score 93.2 against 66.7; 90.1 against 76.3 | [extract], percent [calc] |
| [PredRecon, ICRA 2023](https://ar5iv.labs.arxiv.org/html/2302.04488) against Plan3D | 252.7 against 507.7 s; 184.6 against 310.6 s (−50, −41 %) | 213.1 against 375.5 m; 153.2 against 239.3 m | F-score 80.13 against 78.32; 83.83 against 68.30 | [extract], percent [calc] |
| [Star-Searcher, RA-L 2024](https://arxiv.org/html/2402.16348) (explore and inspect surfaces) against FUEL with camera range 3 m | −15 to −32 % in four scenes | −18 to −28 % | both 100 % complete | [extract], percent [calc] |

- Caveat on SOAR: the paper does not say plainly that the Multi-EE time includes the exploration flight, and the team has different sensors. — [SOAR](https://arxiv.org/html/2409.02738v1)

**How much the extra driving buys** (simulation, one drone, three indoor scenes of 65, 40 and 20 m²; same table, all [text]) — [Implicit indoor reconstruction with frontier exploration, 2024](https://arxiv.org/pdf/2404.10218)

| Variant | Path (m) | Recall at 5 cm | PSNR (dB) |
|---|---|---|---|
| Exploration only, level camera (FUEL) | 57.08 / 27.54 / 15.72 | 0.87 / 0.77 / 0.89 | 27.26 / 16.85 / 19.03 |
| Exploration only, camera pitched | 55.96 / 27.03 / 13.75 | 0.88 / 0.91 / 0.93 | 28.28 / 20.33 / 20.03 |
| Quality tasks only | 104.30 / 47.62 / 31.29 | 0.23 / 0.54 / 0.56 | 16.50 / 14.87 / 16.03 |
| Both merged without switching | 109.09 / 53.42 / 34.55 | 0.73 / 0.79 / 0.90 | 26.66 / 18.87 / 20.59 |
| Explore first, then switch to quality | 108.23 / 55.56 / 40.56 | 0.92 / 0.94 / 0.96 | 30.45 / 22.04 / 21.24 |

- Merging both goals without a switch gave **lower recall than pitched exploration alone in all three scenes** (0.73 against 0.88, 0.79 against 0.91, 0.90 against 0.93) at about 1.9 to 2.5 times the path; the authors say it slows exploration and gets caught in local optima around details. [text], ratio [calc] — [same](https://arxiv.org/pdf/2404.10218)

**Explore pass, then planned pass**
- Roberts et al. fly a default path first, then a planned one of 960 m with about 275 photos. Completeness error 323.3 mm against 583.8 (overhead path) and 330.7 mm (next-best-view). A careful plan beats a blind path by 45 %, but beats simple next-best-view by only 2 % [calc]. [extract] — [Submodular trajectory optimization, ICCV 2017](https://ar5iv.labs.arxiv.org/html/1705.00703)

**Teams and ground robots**
- SPACE: three Turtlebot3 robots with an 84.1 degree RGB-D camera, 5 m range, 100 m² shop. Distance 142 against 247 m, time 321 against 359 s, 3D coverage 91 against 87 %, compared with plain RTAB-Map mapping. This is the closest published match in camera width and robot class. [extract] — [SPACE, 2024](https://arxiv.org/html/2411.02524)
- SPACE also reports "ghosting trails": robots seen by other robots end up in the model, and the damage grows with the number of robots. It cuts teammates out using their known poses. [extract] — [SPACE](https://arxiv.org/html/2411.02524)
- COLMAR (learned, simulation, free-moving cameras): one shared map and a reward for **unique** coverage. At equal budget on Replica: coverage 82.6 % against 67.6 (frontier) and 63.9 (greedy). Team size 1, 2, 3, 4: 72.4, 77.1, 79.4, 80.9 %. Budget 50, 100, 300 steps: 65.1, 72.2, 80.9 %. Both curves flatten. [text] — [COLMAR, 2026](https://arxiv.org/pdf/2607.13524)
- RT-GuIDE runs on a real wheeled Jackal robot at 1 Hz with depth cut at 5 m: coverage 100, 100 and 98.35 % against 72.80, 85.81 and 60.95 % for FisherRF in the larger tests, with 0.013 s per decision against 1.299 s. A simple visibility count was enough. It needs a desktop-class GPU on board. [extract] — [RT-GuIDE, 2024](https://arxiv.org/html/2409.18122v3)
- ActiveSplat (90 degree camera): 92.48 % completeness against 84.90 (NARUTO) and 74.30 % (frontier) on MP3D. It splits the decision into *where* to drive and *which way to look* there. Real test on an omnidirectional robot, without numbers. [extract] — [ActiveSplat, 2024](https://arxiv.org/html/2410.21955v2)
- Assigning viewpoints to the team while keeping earlier assignments stable cut flight time by 15 and 6 % against re-solving a plain multi-robot tour each time (196.2 against 230.1 s; 166.4 against 176.3 s). [extract], percent [calc] — [SOAR](https://arxiv.org/html/2409.02738v1)

### Inferences
- **Order of goals:** explore first, photograph on the way, and let quality change the choice only between nearly equal targets. A full merge is risky (table above).
- **For car-like robots** heading cannot be chosen on the spot, so "which way to look" becomes "from which end and on which side to drive the aisle". Score each candidate path by the unphotographed pieces its camera cone will sweep. This is my transfer from ActiveSplat and Star-Searcher; no paper tested it on car-like robots.
- **Begin photo work while others still explore.** A robot that runs out of exploration targets should take photo clusters at once. SOAR's gain comes from this overlap in time.
- **Transfer limit:** nearly all savings are from drones in simulation. For cars with a minimum turning circle I expect the same direction of effect, size unknown.

### Gaps
- No paper found with a car-like team, and none with seven robots.
- PredRecon says two passes are inefficient but does not split the baseline times by pass.

## 4. Is the number of photos the right target? Storage and bandwidth

### Takeaway
No. Taking a photo costs almost nothing; driving, transmitting and model building cost. Record a somewhat richer set on each robot, share only poses and coverage, and thin afterwards. The photo count matters at the end, because model-building memory grows with it.

### Cited Findings
- VGGT memory and time by number of photos (one GPU): 10: 3.63 GB, 0.14 s; 50: 11.41 GB, 1.04 s; 100: 21.15 GB, 3.12 s; 200: 40.63 GB, 8.75 s. [extract] — [VGGT](https://arxiv.org/html/2503.11651v1)
- Maximum photos on an 80 GB GPU: VGGT 400 to 500, Depth Anything 3 Giant 900 to 1,000, Large 1,500 to 1,600. [extract] — [Depth Anything 3](https://arxiv.org/html/2511.10647v1)
- With a fixed training budget, 10 to 20 % of the frames beat all frames (see section 2). [extract] — [Diversity-driven subset](https://arxiv.org/html/2409.07098v2)
- Team communication, Kimera-Multi, 3 to 5 robots: 24.4 to 145.7 MB in total per mission, against 1,226 to 3,685 MB if all images went to a central computer. [extract] — [Kimera-Multi, T-RO 2022](https://ar5iv.labs.arxiv.org/html/2106.14386)

### Inferences
- **Storage is small [calc].** One uncompressed pair of 640 × 400 (colour 768 kB, 16-bit depth 512 kB) is 1.28 MB. 250 pairs are 320 MB, 500 pairs 640 MB. Seven robots saving one pair per second for 600 s give 5.4 GB in total, under 0.8 GB per robot, before compression.
- **Bandwidth is the scarce part.** Keep images on the robot; send pose, time, sharpness and the list of covered pieces (a few hundred bytes) and fetch only the chosen photos at the end.
- **Better targets:** (1) completeness of the model, (2) time until all robots are finished, (3) metres of extra driving, (4) photos **delivered** after thinning. Report photos taken and photos delivered separately.
- **A laptop GPU with 12 GB** handles about 50 photos at once with VGGT, so 250 or 500 photos must be split into overlapping groups. This is the strongest practical reason for a small final set.

### Gaps
- No measured numbers found for camera recording load on small computers (Jetson class) in a robot team. JPEG and PNG sizes should be measured on the project's own photos.

## 5. What matters on real robots

### Takeaway
The D455 is well suited: its colour sensor has a global shutter, so rolling shutter is not a concern. Real risks are blur while turning, pose error above about 5 cm, depth noise beyond about 3 m, strong slant, and black or shiny goods.

### Cited Findings
**Manufacturer data** (all [text]) — [RealSense D400 datasheet, March 2026](https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf)
- D455 colour sensor: **global shutter**, up to 1280 × 800, up to 90 frames per second. Range 0.4 m to over 6 m.
- Up to 4 m, inside the central 80 % of the image, at HD resolution: absolute error ±2 %, spatial noise ≤ 2 %, temporal noise ≤ 1 %, fill rate ≥ 99 %, on a white wall with the projector on.
- Nearest distance: 520 mm at 1280 × 720, 350 mm at 848 × 480, 260 mm at 640 × 360.
- Depth step grows with distance²: distance² × disparity step ÷ (focal length in pixels × baseline). [text] — [Intel white paper on subpixel linearity](https://realsenseai.com/wp-content/uploads/2019/07/White_Paper_on_Subpixel_Linearity_Improvement-1.pdf)

**Independent measurements**
- D455 at 848 × 480 on a flat target: mean error under 2 cm up to 1.75 m and under 3 cm at 4 m (0.13 % at 4 m), but noise 3.05 % at 4 m, worse than the maker's figure. Noise under 0.5 cm up to 1 m, then growing. The surface gets visibly uneven beyond 1 m. [text] — [Comparison of four stereo cameras, 2025](https://arxiv.org/pdf/2501.07421)
- D455 against a laser scan (1,334 images): noise grows mainly with distance; accuracy also drops sharply at strong slant, and gets worse from about 2.5 m even at small slant. The authors warn that pose and alignment errors are mixed in. [text] — [Hübner et al., ISPRS 2023](https://isprs-archives.copernicus.org/articles/XLVIII-1-W2-2023/1207/2023/isprs-archives-XLVIII-1-W2-2023-1207-2023.pdf)

**Blur, shutter, pose**
- Synthetic scenes, plain Gaussian splatting against the same with correction. Motion blur: 26.63 against 32.20, 22.26 against 30.67, 20.43 against 26.71 dB, no gain in a fourth scene. Rolling shutter: 19.21 against 35.84 dB (Cozyroom). Pose noise: 16.76 against 36.30, 15.09 against 24.03, 20.95 against 34.68, 13.97 against 33.53 dB. The noise size is not stated in the text. [extract] — [Gaussian Splatting on the Move, 2024](https://arxiv.org/html/2403.13327v3)
- RGB-D surface reconstruction with pose correction is robust up to about 5 cm and 5 degrees of pose error; its pose refinement up to 3 cm and 3 degrees; at 10 cm some cameras start inside walls. [extract] — [Neural RGB-D, CVPR 2022](https://ar5iv.labs.arxiv.org/html/2104.04532)
- Practical filters: keep the sharpest frame of each window of 10 to 20 (Laplacian variance) [extract] — [Dense Depth Priors](https://ar5iv.labs.arxiv.org/html/2112.03288); or predict blur from motion and exposure time and reject above 6 px [extract] — [Stipple, 2026](https://arxiv.org/html/2608.00931)
- Star-Searcher lowered speed (2.0 to 1.6 m/s), turning rate (1.2 to 0.9 rad/s) and camera range (3.0 to 2.0 m) from simulation to real flights, partly because of blur. [extract] — [Star-Searcher](https://arxiv.org/html/2402.16348)
- A camera only centimetres above the floor sees much weakly textured ground, which makes reconstruction harder. [extract] — [ES-Gaussian, 2024](https://arxiv.org/html/2410.06613v1)

### Inferences
All [calc], for 640 × 400, 87 degrees wide (focal length about 337 px), 0.35 m high, tilted up 15 degrees:
- **The floor cannot pass a 65 degree slant limit.** The lower image edge meets the floor at 1.25 m, where the slant is already 74 degrees; at 2 m it is 80, at 4 m 85. A 65 degree view would need 0.75 m, which is outside the image. If the slant rule also applies to floor squares, they can never be completed and would keep the photo round alive. *Whether it applies is not stated in my assignment; please check.* The floor is a plane known from the 2D map: model it as a plane, and use photos only for its colour.
- **Height:** the upper edge reaches 2.4 m at 2 m distance and 4.4 m at 4 m. Tall racks need distance, which conflicts with depth noise.
- **Blur by turning:** at 0.6 rad/s, 10 ms exposure gives 2.0 px and 33 ms gives 6.7 px. At 0.3 rad/s half of that. Sideways driving at 0.6 m/s seen from 2 m: 1.0 px and 3.3 px. So limit exposure to about 10 ms and skip photos while turning fast. Simulated cameras usually show no blur, so this will not appear in simulation.
- **Pose error:** 5 cm at 2 m distance is about 8 px, 10 cm about 17 px, 1 degree about 6 px. Uncorrected, that ruins colour detail whatever the number of photos. Refine poses before building the model.
- **Depth noise in metres:** 3.05 % at 4 m is about 12 cm. Weight views by 1/distance⁴ in fusion, or give a photo beyond 3 m half credit.

### Gaps
- Black, shiny and wrapped goods: only forum posts and support answers turned up, and I could not open them. No published fill-rate numbers for a D455 in a warehouse. Test with real black film and metal.
- Exposure and white-balance differences between seven cameras: no study found. Locking both to the same values is common practice, but I have no source with numbers.

## 6. Overall objective: ranked list of what helps most

### Takeaway
First choose better among photos already taken, then ask for a second view only where the first is weak, then let photo needs steer exploration. The first two cost no driving and can be tested on recorded runs without a simulation.

### Cited Findings
| Rank | Measure | Evidence | Fewer photos | Less second pass | Risk to completeness |
|---|---|---|---|---|---|
| 1 | Thin after the run: greedy cover, then remove the most redundant and undo if a piece fails. During the run demand more new pieces per photo (6 to 8 instead of 3) and lower the demand only at the end | [FC-Planner](https://arxiv.org/html/2309.13882v3) −50 to −53 % viewpoints at higher coverage; [SOAR](https://arxiv.org/html/2409.02738v1) online costs +5 to +10 % | 30 to 50 % [estimate] | none by itself | none by the own piece measure; check the 3D model |
| 2 | Quality-based need: 1 near view (≤ 2.5 to 3 m, ≤ 60 degrees) completes a piece; 2 views only otherwise | [DN-Splatter](https://arxiv.org/html/2403.17822) F-score 0.58 to 0.92 from depth; [Dense Depth Priors](https://ar5iv.labs.arxiv.org/html/2112.03288) rooms with a quarter of pixels seen once | up to 50 % [estimate] | large: pieces with one photo no longer cause a trip [estimate] | medium: colour quality and outliers; needs an offline test first |
| 3 | Photo needs as a second criterion when choosing exploration targets, aisle side and direction | [exploration with pitched camera](https://arxiv.org/pdf/2404.10218) recall 0.88 to 0.93 at about half the path or less; [Star-Searcher](https://arxiv.org/html/2402.16348) −15 to −32 % time | small | large: 30 to 60 % [estimate] | low if exploration keeps priority; a full merge failed in the same paper |
| 4 | Start photo tasks while others explore, with stable assignment | [SOAR](https://arxiv.org/html/2409.02738v1) −24 to −31 % total time; stable assignment −6 to −15 % | none | shorter in time, metres similar | low |
| 5 | Stop rule: a photo trip must bring enough pieces per second; report the rest as open | [same paper](https://arxiv.org/pdf/2404.10218): about 2 to 3 times the path for +3 to +4 points of recall; [COLMAR](https://arxiv.org/pdf/2607.13524) flattening budget curve | small | large and adjustable | known, small, visible loss |
| 6 | Floor as a plane, not subject to the slant limit | own geometry, section 5 | depends on the present rule | possibly large | none for shape |
| 7 | Accept a photo only if sharp (predicted blur ≤ 2 px) and the pose is certain | [Gaussian Splatting on the Move](https://arxiv.org/html/2403.13327v3) blur costs 6 to 8 dB in three of four scenes | slightly more photos | none | protects quality on real robots |
| 8 | Refine poses before model building | [Neural RGB-D](https://ar5iv.labs.arxiv.org/html/2104.04532) limit about 5 cm; [Surf3R](https://arxiv.org/html/2508.04508) more views with pose error get worse | none | none | protects quality |
| 9 | Cut teammates out of photos | [SPACE](https://arxiv.org/html/2411.02524) ghosting grows with team size | none | none | prevents false surfaces |

### Inferences
- **Not recommended:** learned uncertainty or Fisher-information planners on the robots. They cost about 1.3 s per decision and a strong GPU, and simple visibility counting covered more in the [RT-GuIDE](https://arxiv.org/html/2409.18122v3) tests.
- **Not recommended:** "fewest photos" as the only goal. It pushes toward far, slanted views, where the D455 is weakest.
- **Test order that needs no simulation:** (a) replay a recorded run and thin with measure 1; (b) repeat with measure 2; (c) build the 3D model from all, from (a) and from (b), and compare completeness and accuracy with the known world; (d) count how many pieces that caused photo-round trips had exactly one photo. The answer to (d) shows how much of the 70 to 170 s measure 2 removes.
- **Only then** one simulation run for measures 3 to 5, because they change the driving.

### Gaps
- Every percentage marked [estimate] is my judgement. The savings of different measures overlap and must not be added.
- Nearly all quoted savings come from other robots (mostly drones), other scenes and simulation.
- I could not check whether the floor squares use the 65 degree rule, or how long the outlines are; both change the ranking of measures 1 and 6.
