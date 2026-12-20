# Simulador 3D didáctico del brazo RRP (`rmcsim`)

Gemelo digital interactivo del brazo del trabajo de curso (*Fundamentos de Robótica*, US 2021/22),
construido **encima** del paquete `rmc` sin modificarlo. El navegador dibuja; todo el cálculo
robótico (cinemática directa e inversa, Jacobiano, dinámica, generación de trayectorias, control)
lo hace el código de `rmc`.

![Modo básico](figures/sim_basico.png)

## 1. Auditoría previa: qué es realmente «el brazo»

Hallazgos relevantes para el simulador (detalle en [AUDIT.md](AUDIT.md), [MODEL.md](MODEL.md)):

| Aspecto | Qué hay en el repositorio |
|---|---|
| Robot | Brazo **R-R-P-P-P-R** de 6 GDL del enunciado; solo el **reducido R-R-P (3 GDL)** tiene cinemática directa/inversa, Jacobiano, dinámica y control. Del de 6 GDL solo existe la tabla DH (`kinematics.full_chain`), con la colocación de `L6` sin validar. **El simulador modela el 3 GDL.** |
| Convenciones | DH **estándar** (`A = Rz(θ)·Tz(d)·Tx(a)·Rx(α)`), transformaciones `p_padre = T·p_hijo`, Euler **ZXZ** intrínseco, gravedad en −z_B. El simulador reutiliza exactamente estas. |
| Dimensiones | `L0=1, L1=0.5, L2=1, L3A=1, L3B=0.5` m (`rmc.parameters.Dimensions`). |
| Motores | `Jm`, `Bm`, relación `N` de las 3 articulaciones (`rmc.parameters.Drive`). No hay encoders, sensores, controladores ni interfaz de comunicación. |
| **Límites articulares / de velocidad / de par** | **No existen en el repositorio.** |
| CAD / STL | **No existen.** La geometría disponible son los cilindros de `RobotParameters.link_segments()` y la figura `legacy/matlab/Enunciado/figRobot6gdl.fig`. |
| Programación del brazo | **No hay una API de programación de un robot físico** ni dependencias de hardware: «programar» el brazo consiste en usar las funciones Python de `rmc` (o los scripts MATLAB del curso). |
| Cinemática inversa | Forma cerrada, hasta 4 soluciones (`ArmKinematics.inverse`); no hay solver numérico. |
| Control | PD, PD+g, PID y par calculado; trayectorias quínticas articulares y cartesianas. |
| Visualización previa | Figuras de matplotlib y `.fig`/Simulink (legado). |

Consecuencias de diseño (todas visibles en la interfaz):

* **Límites y velocidades máximas son provisionales** (marcados «provisional» en la UI y en el JSON del modelo). Por defecto: `q1, q2 ∈ [−π, π]`, `q3 ∈ [−0.9, 1.0] m` (el rango que el propio repositorio usa para muestrear configuraciones), `vmax = 1 rad/s, 1 rad/s, 0.5 m/s`. Son editables (pestaña *Espacio de trabajo* o `rmc-sim --config límites.json`).
* La capa de órdenes del programa del alumno (`arm.move_j`, `arm.move_l`, …) es **nueva y propia del simulador** (no existía): está construida sobre `rmc.trajectory`. El lenguaje es el del proyecto, Python, y los objetos `kin`, `dyn` son los reales de `rmc`.
* Geometría: eslabones = los cilindros del modelo dinámico (radio exterior 0.10 m, tal como `rmc` los usa); motores y guía deslizante = dimensiones leídas de la figura del curso (0.15 m × r 0.10 m; guía 0.50 m × r 0.05 m), **solo visuales**. La columna se dibuja con radio visual 0.05 m (el dato real es solo su altura `L0`). Las muñecas L4–L6 y la pinza **no** se dibujan: no pertenecen al modelo de 3 GDL y el repositorio no define herramienta.

## 2. Arquitectura

```
rmc (sin cambios)            ← lógica compartida: DH, FK, IK, J, dinámica, trayectorias, control
 ▲
rmcsim.config                  límites/velocidades (provisionales)
rmcsim.targets                 clasificación de objetivos, espacio de trabajo, IK iterativa didáctica
rmcsim.motion                  Timeline: planificación (JointQuintic / CartesianReference) + restricciones
rmcsim.hal                     ABSTRACCIÓN DE HARDWARE: ArmDriver (protocolo), VirtualDriver, Arm
rmcsim.program                 ejecución/traza de programas de alumnos (API `arm`)
rmcsim.challenges              retos y comprobación automática
rmcsim.scene                   descripción del modelo para el navegador (DH + geometría)
rmcsim.server                  servidor HTTP local (solo biblioteca estándar) + web/
web/ (Three.js)                visualización e interfaz; sin cálculo robótico propio
```

**Brazo real ↔ virtual.** `Arm` (lógica) solo habla con un `ArmDriver` (`read_joints`, `read_velocities`,
`write_setpoint`, `stop`). `VirtualDriver` es la implementación simulada (servos de posición ideales que
imponen los límites). Un driver para hardware real implementaría el mismo protocolo; el repositorio no contiene
ningún hardware, así que **no existe adaptador real** (ver §6).

**Por qué un servidor local y no Python en el navegador.** `rmc` usa NumPy/SciPy; llevarlo a WebAssembly
(Pyodide) exigiría ~10 MB de descargas desde una CDN (no «sin servicios externos») o reimplementar el
código en JavaScript (duplicar matemáticas, justo lo que se quiere evitar). El servidor es 100 % local
(`127.0.0.1`), de la biblioteca estándar, y solo tres piezas están en JS: Three.js (vendorizado, MIT),
un evaluador DH genérico de 25 líneas (`web/js/kin.js`) y la interfaz.

**Jerarquía cinemática real.** El navegador recibe la **tabla DH** que `rmc` usa y construye
`B → G0 → G1 → G2 → G3` (un `Object3D` por sistema); cada eslabón y motor es hijo de su sistema y se
mueve porque cambia `A_i(q_i)`, no porque se desplace un objeto suelto. Los tests comprueban que
`matrixWorld` de cada grupo coincide con `ArmKinematics.chain.frames` (error < 1e-15).

**Trayectorias.** El servidor planifica con las clases del repositorio, muestrea a 50 Hz y envía el
resultado; el navegador solo lo reproduce. Las órdenes cartesianas usan `CartesianReference` (misma
rama de IK continua, `q̇ = J⁻¹ṗ`); las articulares, `JointQuintic`. No se «dibuja» ningún movimiento que
no salga de ahí. Se rechaza (no se recorta) cualquier plan que salga del espacio de trabajo, viole
límites, cruce una singularidad o requiera velocidades inalcanzables.

**Ejecución de programas.** El programa se ejecuta una vez en el servidor bajo `sys.settrace`; cada línea
(con las variables) y cada movimiento se registran como eventos, y el navegador los *reproduce*:
de ahí salen pausa, reanudación, paso a paso, detención y «línea activa». El estado del brazo para
`arm.position()` dentro del programa es el del movimiento ya simulado.

## 3. Qué hace (guía rápida)

* **Panel 3D**: órbita/zoom/desplazamiento (ratón y táctil), perspectiva ↔ ortográfica, vistas
  iso/frontal/lateral/planta, restablecer, sistemas de referencia B,0,1,2,3, ejes y sentido de las
  articulaciones, **límites** (sectores angulares y carrera de q3 con la posición actual), traza 3D del
  efector, marcas, clic para seleccionar articulación (ficha con eje, sentido positivo y fila DH).
* **Articulaciones**: deslizadores, entrada numérica precisa (animada, rechaza fuera de límites),
  incrementos con paso configurable, HOME, velocidad, modo dinámico (reproducción con par calculado sobre
  `ArmDynamics`, muestra pares pico).
* **Cartesiano**: posición/Euler ZXZ, objetivo (editable, marcador 3D), **cinemática inversa con todas las
  soluciones** (admisibles o no, error, det J, brazo «fantasma» para previsualizar), ir con interpolación
  articular o en recta, error de posición en vivo. Estados diferenciados: *alcanzable*, *fuera del espacio de
  trabajo*, *configuración no admisible (límites)*, *singularidad*, *fallo de convergencia* (solo en la IK iterativa).
* **Programación** (modos Programación/Ingeniería): editor Python con resaltado, 7 ejemplos, ejecutar,
  pausa/reanudar, paso, detener, reiniciar, línea activa, variables, salida, errores con línea y categoría,
  restricciones incumplidas, velocidad de reproducción.
* **Técnico** (Ingeniería): tabla DH, `A_i(q_i)` y `T_B,i`, `R`, Euler, Jacobiano, det J, valores singulares,
  número de condición, elipsoide de velocidades y flecha `v = J q̇`, `M(q)` y `g(q)`, estado de los algoritmos
  (último movimiento, picos de velocidad/aceleración/par, errores numéricos), IK iterativa
  (Newton o mínimos cuadrados amortiguados) con gráfica de convergencia y animación de las iteraciones.
* **Espacio de trabajo** (Ingeniería): nube 3D de configuraciones válidas (rojo = |det J| pequeño), cilindro
  prohibido de radio `A = L1 + L3B` alrededor del eje de q1, rebanadas por planos (clic = nuevo objetivo),
  editor de límites.
* **Retos**: 10 actividades con objetivo, instrucciones, éxito, comprobación automática y 3 pistas progresivas
  (las soluciones nunca se muestran).

API para programas (`arm`): `q`, `position()`, `orientation()`, `jacobian()`, `limits`, `move_j(q)`,
`move_to(p)` (IK + interpolación articular), `move_l(p)` (recta), `move_path(puntos, linear=)`, `home()`,
`wait(s)`, `set_speed(f)`, `set_mode('kinematic'|'dynamic')`, `mark(etiqueta)`, `ik(p)`, `check(p)`.
Además `kin`, `dyn`, `np`, `math`, `TargetError` (con `.category`) y constantes de estado.

## 4. Verificación

`pytest` (≈140 pruebas, `tests/test_rmcsim_*.py`):

* **Geometría = matemáticas**: extremos de los eslabones en HOME == coordenadas leídas de `figRobot6gdl.fig`;
  motores sobre los ejes de articulación para cualquier `q` (esta prueba detectó un error real durante el
  desarrollo: el motor 1 estaba en el sistema equivocado); la tabla DH exportada reproduce `ArmKinematics`
  (≤1e-12); masas del modelo = masas del modelo dinámico.
* **Movimiento**: los perfiles son los de `JointQuintic`; velocidades ≤ vmax y una articulación saturada;
  la recta es recta (desvío < 1e-9) y `J q̇` es tangente; interpolación articular ≠ recta cartesiana; planes que violan límites,
  salen del espacio de trabajo o cruzan una singularidad se rechazan; el modo dinámico sigue la referencia y
  sus pares coinciden con `inverse_dynamics`.
* **IK/espacio de trabajo**: toda `FK(q)` se clasifica coherentemente y `q` está entre las soluciones;
  categorías; la IK iterativa coincide con la forma cerrada (1e-12) y falla honestamente fuera del espacio
  de trabajo; la nube respeta el cilindro prohibido.
* **Programas**: ejemplos sin errores, eventos de línea/variables, categorías de error, bucles infinitos
  abortados, importaciones restringidas, equivalencia con `rmc`.
* **Retos**: cada uno es resoluble por un programa/estado real, rechaza intentos vacíos y no filtra soluciones.
* **Servidor**: mismas cifras que `rmc`, JSON válido, rechazo de `Host`/`Origin` no locales, sin *path traversal*.
* **Navegador real** (`tests/test_rmcsim_web.py`, Playwright/Chromium, se omite si no está): jerarquía
  three.js == `rmc`, deslizadores, IK, ejecución, depurador, errores, ortográfica, espacio de trabajo, retos, sin errores de consola.

## 5. Seguridad

El endpoint de programas **ejecuta código Python del alumno** en el proceso del servidor, con
`builtins` e importaciones restringidos y límites de líneas, tiempo y movimientos. Eso evita
accidentes, **no ataques**. Por eso el servidor solo escucha en `127.0.0.1` y rechaza peticiones con
`Host`/`Origin` no locales (protección frente a DNS *rebinding*). No lo expongas en una red.

## 6. Funcionalidades: implementadas, parciales y pendientes

**Implementadas**: todo lo de §3 y §4.

**Parciales / limitaciones**

* *Hardware*: solo el protocolo `ArmDriver` y el driver virtual; no hay adaptador a un brazo físico (el repositorio no contiene ninguno).
* *Límites, velocidades y pares*: provisionales (no hay datos). No se aplican límites de par.
* *Orientación*: el brazo tiene 3 GDL de posición; no hay control ni error de orientación (se muestra la orientación resultante).
* *Trayectorias*: segmentos parada-a-parada (sin mezcla entre puntos); la recta cartesiana mantiene la rama de IK; no hay interpolación cartesiana de orientación; el círculo se hace con puntos.
* *Pausa de movimientos manuales*: se pueden detener; la pausa/reanudación completa existe en programas.
* *Modo dinámico*: reproduce movimientos con par calculado y modelo perfecto; no modela carga, saturación ni perturbaciones.
* *Geometría*: ver §1 (tubos del modelo dinámico; hueco vs. macizo sigue siendo pregunta abierta de `VALIDATION.md`; motores solo visuales).
* *Editor*: resaltado, números de línea y línea activa; sin autocompletado ni puntos de ruptura.
* *Idioma*: interfaz en español.

**Pendientes**: programación por bloques que genere Python compatible; robot de 6 GDL (muñeca, pinza) cuando haya datos y modelo validado; adaptador de hardware real; importación de CAD/STL; detección de colisiones; mezcla de trayectorias y perfiles trapezoidales/S; internacionalización.

## 7. Instalación y ejecución

**Lo más sencillo:** doble clic en `Simulador.bat` (Windows), `Simulador.command` (macOS) o `simulador.sh` (Linux; o `python iniciar_simulador.py`). La primera vez crea `.venv` e instala NumPy/SciPy (necesita Internet); después abre el navegador directamente.

Manualmente:

```bash
python -m pip install -e ".[dev]"     # numpy, scipy (+ pytest, sympy, matplotlib para desarrollo)
rmc-sim                               # o: python -m rmcsim   → abre http://127.0.0.1:8765/
rmc-sim --port 9000 --no-browser --config limites.json
pytest tests/test_rmcsim_*.py         # verificación (la prueba de navegador requiere node + playwright)
```

Requisitos: Python ≥ 3.10 y un navegador con WebGL (Chrome, Firefox, Safari, Edge; ordenadores y tablets,
conectadas al mismo equipo o al servidor local del propio alumno). No hay `npm`, ni servicios externos, ni
conexión a Internet: Three.js r187 está incluido en `src/rmcsim/web/vendor/three` (licencia MIT).

Ejemplo de `limites.json`:

```json
{"joints": [{"lower": -2.6, "upper": 2.6, "vmax": 1.5}, {"vmax": 1.2}, {"upper": 0.8}]}
```

## 7. Acabado «Industrial»

Variante visual inspirada en robots industriales comerciales (KUKA, ABB, FANUC). Es una **capa independiente**
(`web/js/industrial.js`): cuelga de los mismos grupos de marcos que el acabado original, se construye con la misma
geometría (extremos de cada segmento, radios, ejes y recorrido de cada articulación) y **no calcula cinemática**.
Alternar entre «Original» e «Industrial» no cambia ninguna matriz, ni `q`, ni límites, ni movimiento; las pruebas de
navegador lo comprueban (diferencia exacta 0 en los marcos).

* Carcasas de dos tapas con línea de unión, collarines oscuros, panel de mantenimiento atornillado y rejillas de ventilación.
* Articulaciones de giro con tambor, tapas pintadas con círculo de tornillos y tapa central, juntas, y motorreductor lateral.
* Eje prismático con camisa pintada, vástago cromado y fuelle de goma sobre el recorrido.
* Base con placa de anclaje atornillada y pedestal con brida; brida de herramienta en el extremo.
* Tres paletas: **naranja KUKA**, **blanco técnico** (acento naranja) y **amarillo / negro**.
* Iluminación de estudio, sombras y reflejos solo mientras está activo. El modo Original queda tal cual.

Dónde: simulador RRP (barra superior: Original / Industrial + selector de color) y constructor de robots
(tercer botón «Industrial»; sirve para cualquier robot generado). La elección se recuerda en el navegador.
Límite honesto: es geometría procedural (cilindros, tapas, tornillos); no hay modelos CAD de ningún fabricante.

![Industrial KUKA](figures/industrial_kuka.png)
