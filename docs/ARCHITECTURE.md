# Architecture

```
src/rmc/
├── transforms.py   rigid-body maths: rotations, DH transform, ZXZ Euler (with gimbal lock)
├── inertia.py      cylinder segments → mass, CoM, inertia; Steiner; physical-validity checks
├── parameters.py   RobotParameters: dimensions, material, drives, gravity (single source of truth)
├── kinematics.py   DH chains (3- and 6-DOF), closed-form FK/IK, Jacobian, singularities
├── dynamics.py     Newton-Euler (base frame), M, C q̇, g, drives, forward dynamics, energies
├── trajectory.py   quintic timing, joint/Cartesian references, IK path following
├── control.py      PD, PD+g, PID (anti-windup), computed torque; gain design
├── simulation.py   open/closed-loop integration (SciPy DOP853), results and metrics
├── studies.py      coursework tasks A5 and D4 as reproducible studies (data only)
├── plotting.py     matplotlib figures (presentation only)
├── cli.py          `rmc fk | ik | dynamics | report`
└── symbolic.py     SymPy derivations: symbolic FK/J/det, independent Lagrange model
tests/              pytest suite (unit, reference, regression, integration, performance)
tests/legacy_matlab.py   line-by-line ports of the legacy MATLAB functions (for comparison)
scripts/validation_report.py   regenerates every number in docs/VALIDATION.md
legacy/matlab/      original coursework, kept for reference (not used by the package)
```

Dependencies flow strictly downwards in the list above: models do not know
about controllers, controllers do not know about plotting, and nothing in the
package imports SymPy or matplotlib unless those modules are used.

## Key decisions

**Python instead of MATLAB.** The user chose this. It allows every
calculation to be executed and tested in CI with free tools; SymPy replaces
the Symbolic Math Toolbox for derivations and SciPy replaces Simulink for
integration. The legacy MATLAB code is kept unchanged (minus build artefacts)
under `legacy/`.

**One parameter object, derived mass properties.** Every model is built from
`RobotParameters`. Masses, centres of mass and inertia tensors are computed
from link geometry, tube radii and density, so changing a dimension updates
kinematics *and* dynamics consistently. The derived values reproduce the
legacy hand calculations to 7+ digits (`test_course_link_properties_match_legacy_values`).

**Closed-form kinematics specialised to this arm, generic DH chain alongside.**
FK/IK/Jacobian are closed-form for speed and exactness; the generic
`SerialChain` (DH product, geometric Jacobian) is used to cross-check them and
for the 6-DOF model.

**IK returns all solutions, never guesses.** `inverse()` returns a `(k, 3)` array
with `k ∈ {0, 1, 2, 4}`; an empty array means unreachable. Callers needing one
solution use `inverse_nearest()` (continuity w.r.t. a reference) which raises
`WorkspaceError` instead of silently returning a wrong value.

**Numerical Newton-Euler as the model of record, symbolic Lagrange as the
check.** A numeric RNEA is short, general and exact to round-off. It is
validated against an independently derived symbolic Euler-Lagrange model, the
`Ṁ − 2C` skew-symmetry property, the gradient of the potential energy, energy
conservation in free motion, and hand-computed gravity torques. Generated
closed-form code (as in the legacy 30-digit rational expressions) was rejected:
it is unreadable, hard to keep consistent with parameter changes, and was
measured not to be needed for speed.

**Scalar arithmetic inside RNEA.** For 3-vectors, NumPy call overhead
dominates. Writing the recursion with float tuples made forward dynamics about
15× faster than the first, NumPy-array version of the same algorithm
(2.8 ms → 0.18 ms per call measured during development), which brings a full
closed-loop simulation to about 1 s.

**Controllers as objects behind one interface** (`torque`, `state_derivative`,
`n_states`), so the simulator handles integrator states generically and
controllers can be given a *different* model from the plant to study
robustness.

**Adaptive high-order integration with tight tolerances** (DOP853,
rtol 1e-9). The numerical error is several orders below the quantities being
studied; computed-torque tracking errors of ~1e-8 rad confirm it.

**Pure studies, separate presentation.** `studies.py` returns data;
`plotting.py` and `cli.py` render it. Tests never need a display.
