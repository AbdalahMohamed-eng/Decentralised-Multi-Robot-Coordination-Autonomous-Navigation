# Formation Control

Implementation: `src/langrobot_formation/langrobot_formation/formation_core.py` (pure Python, no ROS).

## Model

Kinematic bicycle, reference point at the rear-axle centre:

```
ẋ = v cos θ     ẏ = v sin θ     θ̇ = v tan δ / L        L = 0.23529 m
|δ| ≤ 0.3733 rad (21.4°)   →  minimum turning radius  R_min = L / tan δ_max ≈ 0.60 m
```

`ackermann_steering_controller` (Humble) is commanded with `(v, ω)` and derives δ from
`tan δ = ω L / v`; the follower therefore computes δ and sends `ω = v tan δ / L`. At `v = 0`
the steering is undefined, so "stop" always means `v = 0`.

## Reference trajectory

Leader trail `T`: polyline of the leader's odometry poses (oldest → newest, last = leader),
5 cm apart, plus a straight virtual tail of length `N·spacing + 2 m` at start-up.
Arc length `s(·)` is measured from a point on `T` to the leader along `T`.
Follower `k` (slot `k`) should sit at `s = k·spacing`.

Because the reference is the *executed* path, a robot that follows it exactly drives through
space the leader has occupied, so curvature of the reference is bounded by what the leader's
own controller could drive (MPPI is configured with `min_turning_r = 0.65 m`).

## Control law (per follower, every control tick)

1. `s_self, d⊥ = project(T, (x, y))`; spacing error `e_s = s_self − k·spacing`.
2. Lookahead `L_d = clip(L_min + k_ld·v, L_min, L_max)`; target `P = T(max(s_self − L_d, 0))`.
3. Pure pursuit: `α = atan2(P_y − y, P_x − x) − θ`,
   `δ = clip(atan2(2 L sin α, |P − p|), ±δ_max)`.
4. Speed: `v* = clip(v_leader + k_gap·e_s, 0, v_max)`. At steady state `e_s → 0`
   (`ė_s = v_leader − v ≈ −k_gap·e_s`). If `|α| > 90°` (target behind) `v* = 0`.
5. Lateral limit: `v* ≤ sqrt(a_lat / κ)`, `κ = |tan δ| / L`.
6. Safety spacing to the robot ahead (straight-line distance `d`):
   `d ≤ min_gap → v* = 0`; `min_gap < d < slow_gap → v* ·= (d − min_gap)/(slow_gap − min_gap)`.
7. Stale leader data (`now − t_rx > comm_timeout`) or no data → `v* = 0`, steering held.
8. Rate limits: `Δv ≤ a_max·dt` (accel), `≥ −a_brake·dt` (brake); `|Δδ| ≤ δ̇_max·dt`
   (URDF steering joint limit 1 rad/s).

No sideways motion is ever commanded; the only outputs are forward speed and a steering angle
limited by δ_max.

## Parameters (`config/formation.yaml`, all overridable)

| Parameter | Default | Meaning |
|---|---|---|
| `num_followers` | 6 | robots behind the leader (launch arg `num_followers`) |
| `spacing` | 0.8 m | rear axle to rear axle along the path (launch arg `spacing`) |
| `v_max` | 0.5 m/s | follower speed limit (URDF wheel limit ≈ 0.5 m/s) |
| `a_max` / `a_brake` | 0.4 / 0.8 m/s² | acceleration / deceleration limits |
| `a_lat_max` | 0.5 m/s² | lateral acceleration limit |
| `max_steering` | 0.3733 rad | URDF + controller limit |
| `steering_rate_max` | 1.0 rad/s | URDF steering joint velocity limit |
| `wheelbase` | 0.23529 m | URDF |
| `k_gap` | 1.0 s⁻¹ | gain on `e_s` |
| `ld_min`, `ld_max`, `k_ld` | 0.30 m, 0.80 m, 1.0 s | lookahead |
| `min_gap`, `slow_gap` | 0.50 m, 0.65 m | safety distance to robot ahead |
| `comm_timeout` | 0.5 s | stale threshold |
| `publish_rate` | 20 Hz | leader broadcast (communication frequency) |
| `control_rate` | 20 Hz | follower loop |
| `trail_ds` | 0.05 m | breadcrumb spacing |

Chassis length is ≈ 0.34 m, so `spacing ≥ ~0.55 m` is the physical minimum; keep
`spacing > slow_gap`.

## Known weaknesses of this controller

* Nearest-segment projection over the whole trail can jump if the trail comes within a few cm
  of itself (e.g. a closed loop shorter than the column length).
* `v_leader` feed-forward uses the leader's reported speed; a leader that reverses is handled
  only by freezing the trail.
* Gains were tuned in a lag-free kinematic model; actuator lag and wheel slip in Gazebo may
  need retuning.
