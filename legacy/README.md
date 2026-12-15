# Legacy MATLAB/Simulink coursework (archived)

Original 2021/22 coursework as it was at commit `0cba45d`, kept for reference
only. It is **not** used by the `rmc` package and is not maintained.

Removed in the rebuild: Simulink build cache (`slprj/`, `*.slxc`), MATLAB
autosaves (`*.asv`), `ficherosVerificacion.zip` (duplicate of the folder of the
same name) and `Enunciado/TrabajoCurso.url` (contained personal data).

Known defects (details in `docs/AUDIT.md`):

* `Entrega/B/ModeloDinamico_R3GDL.m`: gravity acts along the horizontal `x_B`
  axis, so every dynamic simulation and `Entrega/graficas/*dinamica*` figure is
  physically wrong. The inertia and Coriolis terms are correct.
* `Entrega/B/NE_R3GDL.m`: does not run (undefined `rext`, `rint`, `rho`).
* `Entrega/A/jacobiano.m`: returns zero matrices.
* `CinematicaInversa*.m`: NaN at `z = L0`, fabricated results for unreachable
  targets, artificial singularity at `cos q2 = 0`.
* Several functions exist in up to four diverging copies (`Entrega/`,
  `Verificacion/`, `Verificacion/ficherosVerificacion/`, `Verificacion/pruebas/`).

Files are Latin-1 encoded. `*.p` files are obfuscated course material and
require MATLAB.
