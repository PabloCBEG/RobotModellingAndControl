# Robot model: conventions, equations and assumptions

This document is the reference for every formula implemented in `src/rmc`.
All quantities are SI. Joint coordinates are `q = (q1, q2, q3)` in
(rad, rad, m); joint efforts `tau = (tau1, tau2, f3)` are in (N·m, N·m, N) on the
load side of the gearboxes.

## 1. Robot and frames

The arm is an **R-R-P** chain mounted on a fixed column of height `L0`
(robot assigned in the 2021/22 *Fundamentos de Robótica* coursework; full
6-DOF robot is R-R-P-P-P-R).

| symbol | value [m] | meaning |
|---|---|---|
| L0 | 1.0 | column height (fixed) |
| L1 | 0.5 | joint 1 → joint 2 |
| L2 | 1.0 | joint 2 → joint 3 |
| L3A | 1.0 | link 3, segment along the sliding axis |
| L3B | 0.5 | link 3, lateral segment |
| L4, L5, L6 | 1.5, 1.5, 0.5 | wrist, 6-DOF model only |

**Base frame B**: `z_B` vertical upwards; gravity is `g = (0, 0, -9.81) m/s²`.

**Standard DH** (`A_i = Rz(θ_i) Tz(d_i) Tx(a_i) Rx(α_i)`), 3-DOF arm:

| row | θ | d | a | α | joint |
|---|---|---|---|---|---|
| B→0 | π/2 | L0 | 0 | π/2 | fixed |
| 0→1 | q1 + π/2 | 0 | 0 | −π/2 | revolute, axis `z0 = x_B` (horizontal) |
| 1→2 | q2 | L1 | L2 | −π/2 | revolute |
| 2→3 | π/2 | L3A + q3 | −L3B | **0** | prismatic |

Frame 3 of the *reduced* robot uses `α3 = 0` (footnote 1 of the brief allows
re-assigning frame 3 when the wrist is removed). The 6-DOF table
(`rmc.kinematics.full_chain`) uses `α3 = −π/2` so that `z3` is the joint-4 axis.
Both conventions give the same **position** of frame 3; only the orientation
(and therefore the Euler angles) differ. The legacy code used both without
saying so.

At HOME (`q = 0`) the end of link 3 is at `p = (−1, −1, 2) m`.

## 2. Forward kinematics

With `d = L3A + q3`, `A = L1 + L3B` and `w = L2 cos q2 − d sin q2`:

```
x = −d cos q2 − L2 sin q2
y = −A cos q1 − w sin q1
z = L0 − A sin q1 + w cos q1
```

Interpretation: `(y, z − L0)` is the vector `(−A, w)` rotated by `q1`, and
`(−x, w)` is `(d, L2)` rotated by `q2`.

Orientation is reported as intrinsic **ZXZ Euler angles**
`R = Rz(φ) Rx(θ) Rz(ψ)`, `θ ∈ [0, π]`:
`θ = atan2(√(R13² + R23²), R33)`, `φ = atan2(R13, −R23)`, `ψ = atan2(R31, R32)`.
When `sin θ = 0` (gimbal lock, here `cos q1 sin q2 = ±1`) only `φ ± ψ` is
defined; the implementation sets `ψ = 0` and reports `gimbal_lock = True`.

## 3. Inverse kinematics (closed form, all solutions)

From the two planar rotations above:

1. `w² = y² + (z − L0)² − A²`. Requires `w² ≥ 0`: the target must lie outside
   the cylinder of radius `A` around the joint-1 axis. Two branches `w = ±√(w²)`.
2. `d² = x² + w² − L2²`. Requires `d² ≥ 0`. Two branches `d = ±√(d²)`, `q3 = d − L3A`.
3. `cos q2 = (−d x + L2 w)/(d² + L2²)`, `sin q2 = (−L2 x − d w)/(d² + L2²)`.
4. `cos q1 = (−A y + w (z−L0))/(A² + w²)`, `sin q1 = (−w y − A (z−L0))/(A² + w²)`.

This gives up to **four** solutions. Denominators never vanish
(`A > 0`, `L2 > 0`), so there are no artificial singularities. On a workspace
boundary (`w = 0` or `d = 0`) branches merge and are returned once.
`d < 0` (`q3 < −L3A`) is mathematically valid; joint limits are not part of the
supplied data (see VALIDATION.md, open questions).

## 4. Jacobian and singularities

Linear-velocity Jacobian `ṗ = J q̇`:

```
J = [ 0                 d s2 − L2 c2     −c2
      A s1 − w c1       −x s1            s1 s2
      −A c1 − w s1       x c1           −c1 s2 ]
det J = −d · w = −(L3A + q3)(L2 cos q2 − (L3A + q3) sin q2)
```

Singular configurations:

* **`d = 0`** (`q3 = −L3A`, *prismatic retracted*): the second column of `J`
  becomes `L2` times the third, i.e. rotating joint 2 moves the end point
  along the sliding direction of joint 3 and no joint can move it along the
  remaining direction.
* **`w = 0`** (*inner boundary*): the end point is on the cylinder of radius
  `A` around the joint-1 axis; it cannot move radially inward.

`cos q2 = 0` is **not** singular (the legacy IK divided by it).

## 5. Mass properties

All links are tubes with `r_ext = 0.10 m`, `r_int = 0.08 m`, `ρ = 5800 kg/m³`
(linear density 65.6 kg/m). Each link is a set of cylinder segments in its own
DH frame (`RobotParameters.link_segments`); mass, centre of mass and inertia
tensor are computed with the exact cylinder formulas and Steiner's theorem:

| link | segments (in its frame) | mass [kg] | CoM [m] |
|---|---|---|---|
| 1 | (0,0,0)→(0,0,L1) | 32.80 | (0, 0, 0.25) |
| 2 | (−L2,0,0)→(0,0,0) | 65.60 | (−0.5, 0, 0) |
| 3 | (L3B,0,−L3A)→(L3B,0,0)→(0,0,0) | 98.39 | (0.4167, 0, −0.3333) |

The inertia tensor convention is `I = ∫(|r|² E − r rᵀ) dm` (off-diagonal terms
are *negative* products of inertia). Link 3's tensor has `Ixz = +2.733 kg·m²`.

## 6. Dynamics

```
tau = (M(q) + Jr) q̈ + C(q, q̇) q̇ + Br q̇ + g(q)
Jr = diag(N_i² Jm_i),  Br = diag(N_i² Bm_i)
```

| joint | Jm [kg·m²] | Bm [N·m·s/rad] | N | N²Jm | N²Bm |
|---|---|---|---|---|---|
| 1 | 0.00267942 | 0.00019901 | 40 | 4.287 | 0.318 |
| 2 | 0.00288155 | 0.000163655 | 30 | 2.593 | 0.147 |
| 3 | 0.00315627 | 0.000270787 | 20 | 1.263 | 0.108 |

* `M`, `C q̇`, `g` are computed by a recursive Newton-Euler algorithm written
  in the base frame (`rmc.dynamics.ArmDynamics.rnea`); `M` column *j* is RNEA
  with `q̈ = e_j`, no velocity and no gravity.
* Gravity enters through the base-acceleration trick (`a_0 = −g = +9.81 z_B`).
* Rotor inertia is modelled as a constant diagonal term (gyroscopic coupling of
  the rotors is neglected, standard for high reduction ratios).
* **Joint 3 assumption**: for the prismatic joint, `N3² Jm3` only has units of
  mass if `N3` is in rad/m (screw/rack transmission). The course data does not
  state the transmission; the value is used as given (1.263 kg).

## 7. Control

Reference: quintic rest-to-rest profile in joint space,
`s(τ) = 10τ³ − 15τ⁴ + 6τ⁵`.

* **PD (decentralised)**: `tau = Kp e + Kd ė`, `Kp = J ωn²`, `Kd = 2ζJωn`,
  `J = diag(M(q*) + Jr)` at HOME. Steady state satisfies `Kp e_ss = g(q_ss)`.
* **PD + gravity compensation**: adds `g(q)`; zero steady-state error.
* **PID (decentralised)**: `tau = Kp e + Ki∫e + Kd ė`, triple pole at `−ωn`:
  `Kd = 3Jωn`, `Kp = 3Jωn²`, `Ki = Jωn³`. Optional integrator clamp.
* **Computed torque**: `tau = (M + Jr)(q̈r + Kd ė + Kp e) + C q̇ + Br q̇ + g`,
  `Kp = ωn²`, `Kd = 2ζωn`; with a perfect model `ë + Kd ė + Kp e = 0`.

Task D4 goal: HOME + `(−0.15, −0.15, 0.15) m`, IK branch nearest to HOME:
`q_goal = (0.123170, −0.220498, 0.402676)`.
