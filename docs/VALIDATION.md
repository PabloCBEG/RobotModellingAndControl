# Engineering validation

Everything below was **executed**, not estimated. Numbers in §3 are the
verbatim output of `python scripts/validation_report.py` (Python 3.13,
NumPy 2.5, SciPy 1.18, SymPy 1.14, single CPU core in a cloud container);
re-run it to reproduce. Timings vary by machine.

## 1. Status at a glance

| Area | Status | Evidence |
|---|---|---|
| Forward kinematics (position) | **Verified** | closed form = DH product (200 random q, 1e-13 m); = legacy formula; HOME = (−1, −1, 2) m as in the robot figure |
| Euler ZXZ orientation | **Verified** | reproduces R to 1e-12 incl. gimbal lock; = legacy angles where those are defined |
| Inverse kinematics | **Verified** | 4 exact solutions on 20 000 random targets (max error 1.8e-15 m), boundary/singular/unreachable cases, `z = L0` |
| Jacobian, det J, singularities | **Verified** | = finite differences, = geometric Jacobian, det = −d·w checked numerically and symbolically (SymPy) |
| 6-DOF DH chain | **Partially validated** | matches legacy `matricesTH.m` exactly; physical placement of `L6` unresolved (§4) |
| Link mass properties | **Verified** | textbook cylinder formulas, Steiner, = legacy values to 7+ digits |
| Rigid-body dynamics M, C, g | **Verified** | RNEA vs independent symbolic Lagrange model (≤ 5e-12), `Ṁ−2C` skew, `g = ∇V`, hand-computed HOME gravity torques |
| Forward dynamics + integrator | **Verified** | energy conserved to < 1e-8 (relative) over 2 s of free motion without friction; friction strictly dissipative; ID∘FD identity |
| Drive model (N²Jm, N²Bm) | **Partially validated** | matches legacy values; joint-3 transmission units unconfirmed (§4) |
| Computed torque control | **Verified** | error follows the analytic solution e₀(1+ωn t)e^(−ωn t) to 1e-8 |
| PD steady-state error | **Verified** | simulated equilibrium satisfies Kp e_ss = g(q_ss) (rel. 1e-4) |
| PD + g, PID | **Verified (simulation)** | zero steady-state error; PID poles at −ωn checked |
| Robustness to model error | **Indicative** | computed torque with a 10 % heavier plant: bounded, ≤ 7.3 mm/mrad error (one case) |
| Comparison with course reference model `ModeloDinamico_R3GDL_Proof.p` | **Not possible** | obfuscated MATLAB P-code; no MATLAB here |
| Kinematic control with course generator `GTCL_R3GDL.p` | **Replaced, not compared** | obfuscated; replaced by documented Cartesian/joint quintic references |

## 2. Test suite

`pytest` — 81 tests, all passing (about 18 s):

| file | what it covers |
|---|---|
| `test_transforms.py` | DH vs elementary composition, rotations, inverse, Euler round trip and gimbal lock |
| `test_inertia.py` | cylinder formulas, oblique segment, combination/Steiner, legacy values, invalid input |
| `test_kinematics.py` | FK vs DH chain and legacy, Euler, 6-DOF matrices, IK (generic, boundary, singular, unreachable, `z = L0`, `cos q2 = 0`), Jacobian, det, singularities, input validation |
| `test_dynamics.py` | M SPD, RNEA vs Lagrange, Christoffel C and skew property, `g = ∇V`, ID/FD consistency, equilibrium, HOME hand calculation, legacy M/V agreement, legacy gravity root cause, energy conservation, dissipation |
| `test_trajectory.py` | quintic boundary values/peaks/derivatives, circle derivatives, IK path continuity, Cartesian reference consistency (FK, J q̇ = ṗ, q̈ by differences), D4 goal |
| `test_control.py` | gain formulas and PID poles, computed torque vs analytic error dynamics, PD steady-state prediction, PD+g/PID offset removal, robustness, torque limits, anti-windup |
| `test_simulation_cli_studies.py` | free-fall initial acceleration, error handling, task A5 and D4 studies, CLI |
| `test_performance.py` | generous timing bounds for FD, IK and a closed-loop run |

Regression tests pin each legacy defect that was fixed: gravity on joint 1,
gravity-axis root cause, IK at `z = L0`, IK at `q2 = ±π/2`, gimbal-lock
handling, IK on unreachable targets.

## 3. Quantitative results

### Inverse kinematics on 20000 random reachable targets

| metric | legacy MATLAB IK (ported) | new closed form |
|---|---|---|
| max FK(IK(p)) - p over all returned solutions [m] | 1.31e-07 | 1.8e-15 |
| targets where some returned solution is wrong (> 1e-6 m) | 0.0% | 0.0% |
| targets with NaN in the output | 0.0% | 0.0% |
| generating configuration recovered | 100.0% | 100.0% |

### Inverse kinematics edge cases

| case | legacy: max FK error of finite solutions / share with NaN | new |
|---|---|---|
| \|z - L0\| = 0.001 m | 5.6e-11 m / 0% | 1.8e-15 m / 0% |
| \|z - L0\| = 1e-06 m | 7.2e-07 m / 0% | 1.6e-15 m / 0% |
| \|z - L0\| = 1e-09 m | 1.5e-05 m / 0% | 1.6e-15 m / 0% |
| \|z - L0\| = 0 m | nan m / 100% | 1.8e-15 m / 0% |
| unreachable target (inside radius A) | finite, wrong 'solutions' returned for 65% of targets | empty result (0 solutions) |

### Dynamics cross-checks (500 random states)

| comparison | max abs difference |
|---|---|
| RNEA vs Lagrange, M(q) [kg m², kg m, kg] | 3.41e-13 |
| RNEA vs Lagrange, g(q) [N m / N] | 5.23e-12 |
| RNEA vs Lagrange, C(q,q̇)q̇ [N m / N] | 9.09e-13 |
| new vs legacy Ma (relative to max entry) | 2.31e-05 |
| new vs legacy Va (relative) | 4.86e-06 |
| new vs legacy Ga [N m / N] | median 1405, max 2730 |

### Timing (single core, this machine)

| operation | time per call [µs] |
|---|---|
| forward dynamics (M, bias, solve) | 201 |
| inverse dynamics (RNEA) | 109 |
| closed-form IK (4 solutions) | 172 |

### Task A5: circle, 72 points, centre (-1.5, -1.5, 2) m, radius 0.5 m

max |FK(q_i) - p_i| = 1.11e-15 m; min |det J| on path = 1.387; joint ranges: [0.6435, 0.5474, 1.1469] (rad, rad, m)

### Task D4: HOME -> +(-0.15, -0.15, 0.15) m, wn = 10 rad/s

goal q = [0.12317, -0.220498, 0.402676]

| T [s] | controller | max abs error q1, q2 [mrad], q3 [mm] | final error [mrad, mrad, mm] | max abs torque [N m, N m, N] |
|---|---|---|---|---|
| 0.5 | PD | 70.1, 45.2, 23.5 | 68, 43, 17 | 1557, 973, 419 |
| 0.5 | PD + gravity compensation | 8.02, 2.98, 19.6 | 6.7e-05, 0.00058, 0.00025 | 1440, 883, 415 |
| 0.5 | PID | 14.2, 9.56, 10.8 | 3.7e-06, 0.00058, 7.1e-05 | 1505, 876, 422 |
| 0.5 | Computed torque | 1.21e-08, 2.17e-08, 3.97e-08 | 4.1e-12, 2.7e-12, 1.4e-11 | 1410, 888, 428 |
| 1 | PD | 69.3, 43.1, 16.9 | 68, 43, 17 | 1302, 806, 178 |
| 1 | PD + gravity compensation | 3.01, 0.872, 8.08 | 1.6e-05, 0.00018, 5.9e-05 | 1218, 743, 217 |
| 1 | PID | 14.1, 9.79, 3.05 | 1.9e-05, 4.3e-05, 8.6e-05 | 1212, 774, 224 |
| 1 | Computed torque | 2.91e-08, 1.62e-08, 2.3e-08 | 1.7e-10, 5.3e-11, 1.9e-10 | 1201, 743, 210 |
| 2 | PD | 68.2, 42.5, 16.8 | 68, 43, 17 | 1238, 763, 171 |
| 2 | PD + gravity compensation | 0.928, 0.577, 2.41 | 2.9e-07, 2.7e-05, 1.7e-06 | 1155, 722, 211 |
| 2 | PID | 14.8, 10.1, 1.74 | 1.1e-06, 8.8e-06, 1.1e-05 | 1183, 799, 210 |
| 2 | Computed torque | 4.59e-09, 1.41e-08, 1.13e-08 | 4.7e-11, 1.2e-10, 8.2e-11 | 1152, 720, 210 |
| 4 | PD | 67.9, 42.5, 16.8 | 68, 43, 17 | 1225, 767, 168 |
| 4 | PD + gravity compensation | 0.249, 0.168, 0.64 | 1.9e-07, 4e-06, 8.2e-07 | 1142, 720, 210 |
| 4 | PID | 14.9, 10.1, 1.85 | 9.2e-09, 1.1e-06, 1.2e-06 | 1191, 803, 210 |
| 4 | Computed torque | 5.44e-09, 3.75e-09, 3.25e-08 | 1.7e-11, 2.8e-11, 6.4e-11 | 1142, 720, 210 |

(16 closed-loop simulations in 17.2 s)

### Interpretation of task D4

* Holding the goal needs 1.14 kN·m on joint 1, 0.72 kN·m on joint 2 and
  210 N on joint 3, all gravity. At T = 0.5 s the peak efforts rise by about
  23 % on joints 1-2 and double on joint 3 (428 N).
* **PD** without gravity compensation stalls 68 mrad / 43 mrad / 17 mm short
  of the goal at every speed: the error is a static gravity offset
  (`Kp e = g`), not a speed effect. Raising ωn reduces it as 1/ωn².
* **PD + g** and **PID** reach the goal; their transient error grows with speed
  (PD+g: 0.25 → 8 mrad on joint 1 from T = 4 s to 0.5 s). PID's integrator has
  to build up the gravity torque, so its transient error (~14 mrad) is set by
  gravity, not speed.
* **Computed torque** tracks to ~1e-8 at every speed with a perfect model; this
  is the expected theoretical result and also an integrator-accuracy check.
  With the plant 10 % heavier than the model (one case, T = 1 s, ωn = 10 rad/s)
  the maximum error is 4.3 mrad / 6.4 mrad / 7.3 mm and a steady offset of
  the same order remains, because the gravity mismatch is only rejected by the
  PD part of the law.
* No actuator torque limits are given in the data, so saturation is not
  applied in the study (the simulator supports it).

## 4. Assumptions and open questions (need the original robot data sheet)

1. **Hollow vs solid links.** The brief says links are solid ("macizos"); the
   legacy code (and this package) use tubes with r_ext = 0.10 m and
   r_int = 0.08 m, presumably from the per-student data sheet, which is not in
   the repository. The masses (32.8 / 65.6 / 98.4 kg) match the legacy values.
2. **Joint-3 drive.** `N3 = 20` applied to a prismatic joint: the reflected
   inertia `N3² Jm3 = 1.263` is used as a mass in kg (implies N in rad/m).
3. **L6 placement (6-DOF only).** The legacy DH row `d6 = L6` places the tool
   point above joint 6; the robot figures show `L6` horizontal.
4. **Joint and torque limits.** None are given, so IK returns all
   mathematically valid solutions (including `q3 < −L3A`) and no saturation is
   applied by default.
5. **Motor data and gravity.** Taken from the legacy files as given
   (g = 9.81 m/s²); not re-checked against the data sheet.

## 5. What was not validated

* Agreement with the course reference simulator (`*_Proof.p`) and trajectory
  generator (`GTCL_R3GDL.p`): both are obfuscated MATLAB P-code.
* The Simulink models in `legacy/matlab` were not run (no MATLAB/Simulink in
  this environment); they are kept for reference only and inherit the gravity
  error of finding 1.
* Robustness was checked for one parameter perturbation, not systematically.
