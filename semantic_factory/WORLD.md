# Factory world — `worlds/factory.sdf`

**Never loaded in Gazebo.** The container that produced it has no ROS 2, Gazebo or GPU. The SDF is well-formed XML
(parsed) and passes the geometric checks below; whether `gz sim` accepts it (SDF 1.9, Gazebo Harmonic plugin names) is
**unverified** and is the first thing to check on the study machine (`gz sdf -k worlds/factory.sdf`).

## Dimensions

| Item | Value |
|---|---|
| Floor interior | **48.0 m (x) × 30.0 m (y) = 1 440 m²**, flat; origin at the SW interior corner, x east, y north |
| Walls | 0.30 m thick, 6.0 m high, outside the floor rectangle; openings only where a door stands |
| Objects (ground truth) | **127** = 12 rack · 6 machine · 31 pallet · 6 door · 3 forklift · 9 workbench · 26 barrier · 34 obstacle |
| Object footprint | 266.9 m² = **18.5 %** of the floor (racks 10.0 %, machines 3.2 %, pallets 2.1 %, workbenches 1.1 %, obstacles 0.9 %, forklifts 0.6 %, barriers 0.5 %) |
| Pallet/obstacle spacing | nearest-neighbour centre distance: min 1.11 m, median 1.68 m, max 7.79 m — clustered at walls, rack ends and cell sides, not on a grid (seed 20261217) |

## Zone layout (a partition of the floor)

```
 y=30 +-----------+-----------+------------------------------------------------+
      |           |           |  MACHINE CELLS  x 11–48, y 22.5–30             |
      |           |           |  6 machines on the north wall, each with a     |
      |  LOADING  |  STAGING  |  U-shaped safety-barrier apron                 |
      |   BAY     |           +--------------------------------+---------------+
      |  x 0–6    |  x 6–11   |  MAIN WALKWAY  x 11–37.5       |               |
      |  3 dock   |  pallets  |  y 17–22.5                     |   ASSEMBLY    |
      |  doors,   |  forklift +--------------------------------+   x 37.5–48    |
      |  2 fork-  |  charging |  RACKING  x 11–37.5, y 3.5–17  |   y 0–22.5    |
      |  lifts    |  rails    |  3 double rows, 3.0 m aisles   |   9 work-     |
      |           |           +--------------------------------+   benches,    |
      |           |           |  SOUTH WALKWAY  y 0–3.5        |   pallets     |
 y=0  +-----------+-----------+--------------------------------+---------------+
      x=0         x=6         x=11                             x=37.5        x=48
```

| Zone | Rectangle (x0,y0 – x1,y1) m | Contents |
|---|---|---|
| `loading_bay` | 0,0 – 6,30 | 3 dock doors in the west wall (3.0 × 3.6 m, at y = 6, 15, 24), 2 forklifts, 8 pallets, 2 obstacles |
| `staging` | 6,0 – 11,30 | 12 pallets, 1 forklift (charging), 3 exclusion rails (3.0 m, gaps left for traffic), 9 obstacles, north personnel door (x = 8.5) |
| `south_walkway` | 11,0 – 37.5,3.5 | clear lane, 3 obstacles at the edges |
| `racking` | 11,3.5 – 37.5,17 | 3 back-to-back rows (see below), 5 rack-end guards, 5 floor pallets (2 partly in aisles, 3 at the open end of row 3) |
| `main_walkway` | 11,17 – 37.5,22.5 | 5.5 m wide zone; centre lane y 19–20.5 kept clear; 3 pallets and 8 obstacles at its edges |
| `machine_cells` | 11,22.5 – 48,30 | 6 machines against the north wall, 18 barriers, 2 obstacles |
| `assembly` | 37.5,0 – 48,22.5 | 9 workbenches (5 along the east wall, an island, a back-to-back pair, a QA table), 3 pallets, 10 obstacles; east and south personnel doors |

**Racking.** Rows are 2.2 m deep (back-to-back), 4.5 m high; centre lines y = 5.1, 10.3, 15.5. Rows 1–2 have four 5.7 m
modules with 0.4 m gaps; row 3 has three 5.7 m modules and a 2.7 m end module, leaving an open 3 m end bay used for
floor pallets. **Aisles between rows: 3.0 m clear** (y 6.2–9.2 and 11.4–14.4). South cross-aisle (wall to rack face) 4.0 m; north cross-aisle (rack face at y = 16.6 to the nearest machine-cell barrier rail at y ≈ 26.0) ≈ 9.4 m.

**Machine cells.** Machine sizes (sx × sy × sz, m): CNC mill 3.2×2.6×2.4 (×2), lathe 3.0×1.5×1.7, press 2.6×2.4×3.2,
laser cutter 4.0×2.2×2.0, injection moulder 4.2×2.4×2.6. Each stands 0.5 m off the north wall; its barrier front rail
is 0.9 m ahead of the machine face with two 0.85 m side rails.

**Object size ranges (m).** machine 2.6–4.2 × 1.5–2.6 × 1.7–3.2 · rack 2.7–5.7 × 2.2 × 4.5 · pallet 1.2 × 0.8 × 0.15–1.5 (empty or loaded) ·
door 0.12 × 1.0–3.0 × 2.1–3.6 · forklift 2.6 × 1.15 × 2.1 · workbench 0.8–3.0 × 0.8–1.8 × 0.9 ·
barrier 0.1–5.1 × 0.1–3.0 × 0.5–1.1 · obstacle 0.3–1.0 × 0.3–1.0 × 0.5–1.2 (bins, drums, cones, carts, crates, extinguishers, cable reels, tool chests).

## Are the aisles wide enough? (what was checked, and what is assumed)

- **Checked in the generator (pure geometry):** with every object's footprint grown by a clearance radius *r*, 13 key points
  (three dock-door fronts, both rack aisles, both walkways, a machine apron, the assembly area, every personnel door)
  stay in one connected free region for all *r* ≤ **0.70 m** (0.1 m grid; first failure at 0.75 m).
- **Ackermann condition:** minimum turning radius `R = L / tan δmax`; a U-turn in an aisle of width `A` needs roughly
  `2R + w ≤ A`. The only numbers available are from `docs/CODEBASE_AUDIT.md` (a *static* audit of the upstream
  `ackermann_robot`, never run): wheelbase `L` = 0.235 m, `δmax` = 21.4° ⇒ `R ≈ 0.60 m` (Nav2 MPPI configured with
  `min_turning_r` 0.65 m), chassis box ≈ 0.34 m long, rear track 0.18 m (width ≈ 0.25 m with wheels, my estimate).
  With those: `2·0.65 + 0.25 ≈ 1.6 m ≤ 3.0 m`, so the 3.0 m rack aisles allow a U-turn with ~1.4 m to spare.
  **This holds only if the robot of the LiDAR study is that robot** — not confirmed (`INTERFACE.md` item 4). If its
  `L` is larger than ≈ 0.6 m, re-space the racks (`row_y` in `tools/gen_factory_world.py`), regenerate, re-derive.

## Provenance and the ground-truth rule

`tools/gen_factory_world.py` (seeded, deterministic) writes `factory.sdf`. `tools/derive_inventory.py` then parses **only
the SDF** into `factory_inventory.json` (class, pose, dimensions, zone, one entry per object) and independently checks:
class set, unique ids, one collision box per model with visual = collision, no pairwise overlap, each object inside its named
zone. `tests/test_world.py` confirms the committed SDF is reproducible from the generator, the committed inventory from the SDF
(with matching SHA-256), and that every object model is in the inventory and vice versa. Model names are
`<class>__<zone>__<tag>`; the class comes from the name.

**The inventory, the SDF's model names and `semantic_eval/` are the evaluator's. No detection or association code may read them.**
(The SDF necessarily reaches Gazebo for rendering; what must not reach the pipeline is any object *pose* or *identity*
list, and the camera must see only rendered pixels.)

## Deviations from the brief (recorded at harness stage)

1. **Walls, floor and zone decals are not in the object list.** They are not in the brief's class set. They are in the SDF as
   `structure__*` (floor, 16 wall/lintel segments) and `zone__*` (visual-only floor paint, no collision), listed in the
   inventory under `structure_not_objects` and `zones`, and ignored by the evaluator. A wall is *not* a "wall" class; a detector
   that returns one is scored as a false positive of whatever class it picked.
2. **Everything is a flat-coloured box.** One collision and one visual box per object, no textures, no mesh detail, no
   rack uprights/beams, no machine controls, no forklift forks or mast, no lighting variation beyond one sun and ambient.
   Realistic *layout, scale and density*; **not realistic appearance.** A detector trained on real images faces a domain gap and
   class colours are a free cue (racks blue, barriers red, pallets tan…). Whatever the study measures, it is measured on this world.
3. **Doors** are closed leaf boxes in the wall plane (0.12 m thick) filling the opening, with lintels above; they never open.
4. **Forklifts** are static, parked with the mast down; **no people** and no moving objects.
5. **Single collision box per object** (racks and workbenches are solid blocks, not open frames): LiDAR cannot see through racks
   or under benches as it could in a real facility. This makes the world *harder to explore* in places (solid racking) and *easier to map*.
6. **Clearance radius 0.45 m** used as the design target is an assumption; the audit's costmap `robot_radius` is 0.16 m, so it is deliberately conservative.
7. **Aisle width of 3.0 m** is a layout choice, checked only against the audit's unverified robot numbers (above).
8. **Hall size**: 48 × 30 m is one hall. Robots with a ≈ 0.34 m chassis (audit figure) are small
   against it, and racks 4.5 m high dwarf a camera mounted at ≈ 0.1 m; seven robots in 1 440 m² is sparse.
