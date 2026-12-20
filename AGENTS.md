# AGENTS.md — map of this repository for AI assistants

Read this first. Everything below was checked against the code (commit on branch
`claude/project-thread-mgn7eu`, PR #2 → `main`). Human docs: `README.md`, `docs/*.md`.

## 1. What this is

University robotics coursework (Fundamentos de Robótica, Univ. de Sevilla 2021/22), rebuilt:

1. **`rmc`** (`src/rmc`): validated Python model of a **3-DOF R-R-P arm** (the reduced version of
   the assigned 6-DOF R-R-P-P-P-R robot): kinematics, dynamics, trajectories, control.
2. **`rmcsim`** (`src/rmcsim`): interactive **3D educational simulator** (digital twin) on top of `rmc`.
3. `legacy/matlab`: original MATLAB/Simulink coursework, kept for reference only (not used by code;
   it contains a known gravity-axis bug, see `docs/AUDIT.md`).

There is **no physical robot, no hardware interface, no CAD, and no documented joint/velocity/torque
limits** in the repo. Never invent them; limits in `rmcsim` are explicitly *provisional*.

## 2. Conventions (do not change silently)

* SI units; joints `q = (q1, q2, q3)` in (rad, rad, m); efforts (N·m, N·m, N), load side.
* Base frame B: `z_B` up, gravity `−z_B`. DH **standard**: `A = Rz(θ)Tz(d)Tx(a)Rx(α)`;
  `p_parent = T · p_child`. Joint *i* moves about/along `z_{i−1}` (frames list: `[T_B0 … T_B3]`).
* Euler: intrinsic **ZXZ**, `R = Rz(φ)Rx(θ)Rz(ψ)`, θ∈[0,π]; gimbal lock handled explicitly.
* Dimensions (m): L0=1, L1=.5, L2=1, L3A=1, L3B=.5 (L4–L6 only in the unvalidated 6-DOF DH table).
  Forward kinematics (closed form): d=L3A+q3, A=L1+L3B, w=L2·c2−d·s2,
  x=−d·c2−L2·s2, y=−A·c1−w·s1, z=L0−A·s1+w·c1. HOME q=0 → p=(−1,−1,2).
* det J = −d·w. Singularities: d=0 (q3=−L3A) and w=0 (inner cylinder of radius A around the joint-1
  axis, which is the line through (·,0,L0) parallel to x_B). Targets with y²+(z−L0)²<A² are unreachable.

## 3. Layout

```
src/rmc/            core model (single source of truth)         ── no dependency on rmcsim
  transforms.py       rotations, DH transform, ZXZ Euler, wrap_to_pi
  inertia.py          cylinder segments → mass/CoM/inertia
  parameters.py       RobotParameters (Dimensions, LinkMaterial, Drive[3], gravity); link_segments()
  kinematics.py       SerialChain (DH), arm_chain/full_chain, ArmKinematics: position, forward,
                      inverse (all ≤4 solutions), inverse_nearest, jacobian, jacobian_determinant, singularity
  dynamics.py         ArmDynamics: Newton-Euler (RNEA), M, g, C·q̇, forward/inverse dynamics
  trajectory.py       JointQuintic, CartesianPath(line/circle_xy), CartesianReference, ik_along_path
  control.py          PD, PD+g, PID, ComputedTorque controllers + gain design
  simulation.py       solve_ivp closed/open-loop simulation
  studies.py plotting.py cli.py symbolic.py   coursework tasks, figures, `rmc` CLI, SymPy cross-check
  robot/              GENERIC serial-robot engine (no viewer dependency, see docs/ROBOT_BUILDER.md)
    model.py            Robot/Link/Joint/Inertial/Visual dataclasses, schema `rmc.robot` v1, validate() (None = unknown)
    kinematics.py       Chain: frames, jacobian, singularity, inverse (numeric DLS), sample_workspace
    dynamics.py         Dynamics (generic RNEA), dynamics_availability() (refuses when data is missing)
    templates.py        SerialBuilder, templates (rrp_reference built from the repo's DH/params), composite_joint
    ops.py              validity-preserving edits (add/remove/duplicate/move), estimate_inertial
    motion.py           RobotPlanner → Timeline (joint / to point / Cartesian line), MotionError categories, demo-vs-vmax speeds
    io.py               JSON (versioned) + URDF subset (reports what it cannot represent)
src/rmcsim/         simulator (this is the part built for the 3D app)
  config.py           JointSpec/SimConfig: limits, vmax (PROVISIONAL, editable, JSON-overridable)
  targets.py          classify_target (reachable|unreachable|limits|singular), best_joint_solution,
                      sample_workspace, workspace_slice, iterative_ik (newton|dls), TargetError
  motion.py           MotionPlanner → Timeline (t,q,qd,qdd,p[,tau]); joint_move / linear_move / wait;
                      refuses plans violating limits/workspace/singularities; mode kinematic|dynamic
  hal.py              ArmDriver (Protocol), VirtualDriver (limits enforced), Arm (planner+driver)
  program.py          run_program(): executes student Python under sys.settrace → event list;
                      ProgramArm = the `arm` API (move_j, move_to, move_l, move_path, home, wait,
                      set_speed, set_mode, mark, ik, check, position, orientation, jacobian, limits)
  challenges.py       10 challenges: public_catalog() (no solutions) + check_challenge()
  scene.py            model_description() (DH, link cylinders, actuators) + fk_report() for the UI
  robotapi.py         stateless /api/robot/* service for the generic builder (uses rmc.robot only); move/program/examples
  robotprogram.py     generic `arm` API + run_robot_program() (shares the sandbox in program.execute_traced)
  examples_generic/   example programs valid for any robot
  server.py           stdlib ThreadingHTTPServer: JSON API + static files; local-only (Host/Origin checks)
  examples/*.py       student example programs (first line `# Title`)
  web/                front end, no build step: index.html (RRP simulator), builder.html (generic builder),
                      css/, js/{app,scene3d,kin,player,editor,api}.js, js/{builder,robot3d,plots,industrial}.js,
                      vendor/three (three.js r187 + OrbitControls, MIT)
tests/              pytest: test_* for rmc (81) and test_rmcsim_* (58), tests/web/e2e.mjs (Playwright)
docs/               AUDIT, ARCHITECTURE, MODEL, VALIDATION (rmc); SIMULADOR, GUIA_PROFESOR (rmcsim)
iniciar_simulador.py, Simulador.bat/.command, simulador.sh   one-click launchers (create .venv, pip -e, run)
```

Dependency direction: `rmc` ← `rmcsim` ← `web`. Never import `rmcsim` from `rmc`.

## 4. How the simulator works (data flow)

1. Browser loads `/api/model` (`scene.model_description`): DH table, link cylinders, actuators, limits.
   `scene3d.buildArm` builds a **real Object3D hierarchy** `B→G0→G1→G2→G3`; `kin.js` is a *generic* DH
   evaluator (no robot-specific maths) so sliders move the hierarchy locally at 60 Hz.
2. Everything else is computed in Python: `/api/fk` (frames, Jacobian, SVD, det, Euler, M/g),
   `/api/ik` (all solutions + verdict), `/api/ik_iterative`, `/api/move` (a sampled Timeline at 50 Hz),
   `/api/workspace`, `/api/slice`, `/api/program`, `/api/config` (GET/POST limits),
   `/api/challenges`, `/api/challenge/check`, `/api/examples`.
3. The browser only **plays back** timelines (`player.js`). Program execution = server runs the whole program
   once, recording `line` (with variable snapshot), `motion` (Timeline), `print`, `mark`, `error`, `end`
   events; the UI replays them, which gives pause/step/stop and active-line highlighting.
4. Error vocabulary used everywhere: `reachable`, `unreachable` (no IK solution), `limits` (solutions exist,
   all outside limits), `singular`, `no_convergence` (iterative IK only), plus `syntax`/`python`/`limit`
   (resource limits) for programs. Plans are **rejected, never clamped**.
5. Learning modes (Básico / Programación / Ingeniería) are only CSS/tab visibility on top of one shared state.

### Generic robot builder (second front end)

`builder.html` + `js/builder.js` edit a robot **JSON** (schema `rmc.robot`), POST it to `/api/robot/*` and draw the
returned 4×4 matrices with `js/robot3d.js` (two interchangeable appearances, *commercial* PBR / *classic* flat, hanging from the
same frame groups). No kinematics in JS. Structural edits go through `rmc.robot.ops` (always valid); free edits are checked by
`Robot.validate()` and an invalid robot is never analysed. The RRP simulator above is unchanged; `rmc.robot.rrp_reference()` rebuilds
the same arm from the repo's DH table/parameters and tests prove FK, Jacobian and RNEA equal `ArmKinematics`/`ArmDynamics`.

### Industrial skin (visual only)

`js/industrial.js` builds painted housings, joint drums, slide units, base plate and hardware from the SAME geometry the original
skin uses; `scene3d.js` (`ArmScene.setSkin`, RRP simulator) and `robot3d.js` (`RobotView.setStyle('industrial')` + `setPalette`,
generic builder) hang it from the existing frame groups. It must never compute or alter a transform: e2e tests assert identical
frame matrices, q and tcp across skins.

## 5. Invariants that tests enforce — keep them true

* Visual geometry = math: link segment ends at HOME equal the course figure coordinates; each actuator
  axis equals its joint's axis (`z_{i−1}`) for any q; exported DH reproduces `ArmKinematics`; the three.js
  `matrixWorld` equals `chain.frames` (`tests/test_rmcsim_geometry.py`, `tests/web/e2e.mjs`).
* Motions are the repo's own `JointQuintic`/`CartesianReference`; speeds ≤ vmax; Cartesian lines are straight.
* Do not duplicate robotics maths in JS or in `rmcsim`: call `rmc`.
* Generic engine: unknown data stays `None` (never defaulted); dynamics is refused unless every moving link has mass+CoM+physical
  inertia; `estimated` data yields status `estimado`; changing appearance never changes a transform; the generic RRP equals the
  original (`tests/test_robot_kinematics.py`, `test_robot_dynamics.py`).
* Challenges are solvable by real programs and never leak solutions (`test_rmcsim_challenges.py`).
* The program endpoint runs student code: keep restricted builtins/imports, step/time/motion limits, and the
  local-only Host/Origin check.

### Web build without a server (Pyodide)

`scripts/build_web.py` → `dist/`: same front end + `packaging/web/static-shim.js` (replaces `fetch('/api/…')`) +
`packaging/web/pyworker.js` (Pyodide worker running `rmcsim.server.handle_api` over `build_routes`). Zero backend duplication:
`server.py` exposes `build_routes()` / `handle_api()` used by both the HTTP handler and the browser. `vercel.json` deploys it.

## 6. Commands

```bash
python -m pip install -e ".[dev]"     # numpy, scipy, pytest, sympy, matplotlib, ruff, mypy
rmc-sim [--port N --no-browser --config limits.json]   # or: python iniciar_simulador.py
pytest -q                              # ~140 tests; browser test needs node + playwright (auto-skipped)
ruff check src tests scripts && ruff format --check src/rmcsim && mypy src
```

CI (`.github/workflows/ci.yml`): Python 3.10 and 3.13 — ruff, mypy (numpy 2.2 on 3.10 is stricter about
`float64` array types: annotate with `FloatArray`), pytest.

## 7. Known gaps / open questions (do not paper over)

Generic builder: challenges and autocomplete still RRP-only (programming + trajectories + plots are generic; speeds default to a *demo* basis when `vmax` is undefined; τ(t) is inverse dynamics of the reference, needs complete physical data), actuators/friction/loads stored but unused in dynamics,
no GLTF import, no parallel robots (see `docs/ROBOT_BUILDER.md` §9). RRP simulator: limits/speeds/torques provisional; 3-DOF only (no wrist L4–L6, no gripper; L6 placement of the 6-DOF
table unvalidated); position-only control (no orientation error); stop-and-go waypoints (no blending);
hollow-vs-solid links and joint-3 drive units are open (`docs/VALIDATION.md`); no real-hardware adapter;
no block-based programming; UI is Spanish only. Full status table: `docs/SIMULADOR.md` §6.
