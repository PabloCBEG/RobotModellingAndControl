# RobotModellingAndControl

Kinematics, dynamics and control of a 3-DOF **R-R-P** robot arm (the reduced
version of the R-R-P-P-P-R robot assigned in the *Fundamentos de Robótica*
coursework, Universidad de Sevilla, 2021/22), rebuilt as a tested Python
package.

The original MATLAB/Simulink coursework is kept in [`legacy/matlab`](legacy/matlab).
It was audited ([docs/AUDIT.md](docs/AUDIT.md)): among other issues its
dynamic model applied gravity along a horizontal axis, the Jacobian
deliverable was empty and the dynamic controllers were missing. This package
replaces it with a single, validated implementation.

## What it does

| Coursework task | Implementation |
|---|---|
| A1-A2 DH table, homogeneous transforms (6-DOF) | `rmc.kinematics.full_chain`, `SerialChain.frames` |
| A3 forward kinematics, ZXZ Euler angles | `ArmKinematics.position`, `.forward` |
| A4 inverse kinematics, all solutions | `ArmKinematics.inverse` (closed form, up to 4 solutions) |
| A5 circular trajectory (≥ 72 points) | `rmc.studies.circle_study` |
| A6 Jacobians and singularities | `ArmKinematics.jacobian`, `.inverse_jacobian`, `.singularity`; symbolic in `rmc.symbolic` |
| B1 inverse dynamics, mass properties | `ArmDynamics` (Newton-Euler), `RobotParameters.link_mass_properties` |
| B2 dynamic simulator | `rmc.simulation.simulate_open_loop` |
| C kinematic control / trajectory generation | `rmc.trajectory` (joint and Cartesian quintic references) |
| D1-D4 PD, PID, computed torque; HOME → +(−0.15, −0.15, 0.15) m | `rmc.control`, `rmc.studies.control_study` |

## Install

```bash
python -m pip install -e ".[dev]"     # numpy, scipy (+ sympy, matplotlib, pytest for dev)
```

Python ≥ 3.10. Runtime dependencies are only NumPy and SciPy; SymPy
(`[symbolic]`) and matplotlib (`[plot]`) are optional.

## Use

```bash
rmc fk "0 0 0"                  # position, Euler ZXZ, det J, singularities
rmc ik "-1.15 -1.15 2.15"       # all IK solutions + FK check
rmc dynamics "0.1 0.2 0.3" "0 0 0"
rmc report --out results        # task A5 + D4 figures and summary.json
```

```python
import numpy as np
from rmc import ArmKinematics, ArmDynamics
from rmc.control import ComputedTorqueController, computed_torque_gains
from rmc.simulation import simulate_closed_loop
from rmc.trajectory import JointQuintic

kin, dyn = ArmKinematics(), ArmDynamics()
q_goal = kin.inverse_nearest([-1.15, -1.15, 2.15], q_ref=[0, 0, 0])
kp, kd = computed_torque_gains(wn=10)
res = simulate_closed_loop(dyn, ComputedTorqueController(dyn, kp, kd),
                           JointQuintic(np.zeros(3), q_goal, 1.0), t_final=3.0)
print(res.metrics()["max_abs_error"])
```

![Task D4 at T = 0.5 s: PD, PD + gravity compensation, PID and computed torque](docs/figures/control_T0.5s.png)

Conventions (frames, units, sign of torques, Euler convention) are in
[docs/MODEL.md](docs/MODEL.md). Gravity acts along `−z_B`; joint efforts are on
the load side of the gearboxes.

## 3D simulator (`rmcsim`) · Simulador 3D

An interactive, educational **digital twin** of the 3-DOF arm: 3D view with a real kinematic hierarchy,
joint sliders and limits, forward/inverse kinematics with all IK solutions and status classification,
Jacobian/singularity tools, workspace visualisation, joint and Cartesian trajectories, a Python editor with
step-by-step debugging, three learning modes and ten graded challenges. All robotics maths is delegated to
`rmc`; the browser only draws. Joint limits and speeds are **provisional** because the repository has none.

**Doble clic** (instala lo necesario la primera vez, requiere Python ≥ 3.10 e Internet esa vez): `Simulador.bat` (Windows), `Simulador.command` (macOS), `simulador.sh` (Linux) o `python iniciar_simulador.py`.

```bash
python -m pip install -e .
rmc-sim            # http://127.0.0.1:8765/  (local only: it executes student code)
```

![Simulator, engineering mode](docs/figures/sim_ingenieria.png)

Docs: [docs/SIMULADOR.md](docs/SIMULADOR.md) (architecture, audit, implemented/partial/pending),
[docs/GUIA_PROFESOR.md](docs/GUIA_PROFESOR.md) (teacher guide).

### Robot builder · Constructor de robots (`builder.html`)

Beyond the RRP: build **any serial manipulator** (R, P, helical and fixed joints; cylindrical/spherical/planar as
expanded composites), parametrise links (visual primitives, mass, CoM, inertia — unknown stays unknown) and study it with
one generic engine (`rmc.robot`): FK, Jacobian, singularities, numeric IK, workspace, recursive Newton-Euler, with honest
*calculado / estimado / no disponible* status. Two switchable 3D looks (commercial PBR / classic didactic), a robot library,
versioned JSON and partial URDF. The original RRP is kept as a validated reference template. Open
`http://127.0.0.1:8765/builder.html` after `rmc-sim`. Docs: [docs/ROBOT_BUILDER.md](docs/ROBOT_BUILDER.md).

![Robot builder](docs/figures/builder_comercial.png)

## Verify

```bash
pytest                                   # ~250 tests (browser tests need node + playwright)
python scripts/validation_report.py      # regenerates the numbers in docs/VALIDATION.md
```

The dynamics are cross-checked against an independent symbolic Euler-Lagrange
derivation, energy conservation and hand calculations; computed-torque control
against its analytic error dynamics. See [docs/VALIDATION.md](docs/VALIDATION.md)
for what is verified, what is only partially validated and the open
questions.

## Documentation

* [docs/AUDIT.md](docs/AUDIT.md): findings on the original implementation
* [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): structure and design decisions
* [docs/MODEL.md](docs/MODEL.md): equations, conventions, assumptions
* [docs/VALIDATION.md](docs/VALIDATION.md): validation strategy and results
* [docs/ROBOT_BUILDER.md](docs/ROBOT_BUILDER.md): generic robot builder and engine (data model, conventions, status)

## Licence

MIT, see [LICENSE](LICENSE). The course brief and the obfuscated course files
(`*.p`) in `legacy/matlab` belong to their authors.

## Versión portable (un solo ejecutable)

`packaging/launcher.py` + PyInstaller generan un único archivo (~70 MB) que no necesita Python instalado.
El flujo `.github/workflows/release.yml` lo construye para Windows, macOS y Linux:
Actions → «Portable build» → «Run workflow», y se descarga de los artefactos de la ejecución
(o se adjunta a una Release al crear una etiqueta `vX.Y`). En local: `pip install pyinstaller` y el
comando del flujo. No está firmado: Windows SmartScreen y macOS Gatekeeper pedirán confirmación la primera vez.

## Versión web sin servidor (Vercel)

`python scripts/build_web.py` genera `dist/`: la misma interfaz, pero las llamadas `/api/*` las responde
**el mismo código Python** (`rmc` + `rmcsim`) ejecutándose en el navegador con Pyodide (numpy + scipy),
dentro de un Web Worker. No hay servidor que ejecute código ajeno: el programa del alumno corre en su propio
navegador. La primera carga descarga unos 30 MB de Python/numpy/scipy desde jsDelivr (después queda en caché).
`vercel.json` ya apunta a ese build (`outputDirectory: dist`). Prueba local: `python -m http.server -d dist 8000`.

## Acabado industrial

Botón «Industrial» (simulador y constructor): el mismo brazo con carcasas, juntas, tornillería y paneles al estilo de los
robots industriales comerciales, en naranja KUKA, blanco técnico o amarillo/negro. Solo cambia el aspecto, nunca la cinemática.
Detalles en `docs/ROBOT_BUILDER.md`.
