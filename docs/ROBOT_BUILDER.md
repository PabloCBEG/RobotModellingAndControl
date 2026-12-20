# Constructor y motor genérico de robots (`rmc.robot` + `builder.html`)

Evolución del simulador del RRP hacia un entorno de modelado de **manipuladores seriales configurables**.
El mismo motor trabaja con cualquier robot: no hay código específico por topología.

![Constructor](figures/builder_constructor.png)

## 1. Auditoría resumida (punto de partida)

| Pieza | Estado | Decisión |
|---|---|---|
| `rmc.kinematics` (`SerialChain`, DH estándar) | Correcta pero atada a tablas DH y a 3 GDL (`ArmKinematics`: IK cerrada solo del RRP) | Se conserva intacta como **referencia**; el motor genérico se valida contra ella |
| `rmc.dynamics` (`ArmDynamics`) | RNEA específico (ejes `z_{i-1}`, 3 GDL) | Se conserva; nuevo RNEA genérico validado contra ella |
| `rmcsim` (HTTP + three.js) | Todo orientado al RRP (3 articulaciones fijas en `config.py`, `scene.py`, `kin.js`) | Se conserva sin cambios; el constructor es una página y una API nuevas (`/api/robot/*`) |
| Front end 3D | Jerarquía derivada de la tabla DH; sin nociones de enlace/visual/inercial | Visor nuevo (`robot3d.js`) que solo dibuja matrices calculadas en Python |

El simulador original (`index.html`, retos, editor de programas) **no se ha tocado**; sus tests siguen pasando.

## 2. Arquitectura

```
rmc.robot.model        definición del robot (datos puros, versionados, validación estructural)
rmc.robot.kinematics   Chain: FK, Jacobiano, singularidades, IK numérica, espacio de trabajo
rmc.robot.dynamics     Dynamics: RNEA genérico, M(q), g(q), C q̇, dinámica directa; disponibilidad
rmc.robot.templates    plantillas (misma estructura que un robot hecho a mano) + RRP del repositorio
rmc.robot.ops          ediciones que conservan la validez (añadir/quitar/duplicar/mover, compuestas, estimar inercia)
rmc.robot.io           JSON versionado (nativo) y subconjunto de URDF
rmcsim.robotapi        servicio JSON sin estado (/api/robot/*)           ← usa solo rmc.robot
web/builder.html + js/builder.js + js/robot3d.js                         ← edita JSON, pide cálculos, dibuja
```

Separación pedida: definición / geometría (visual) / cinemática / dinámica / referencias / simulación / 3D / UI /
persistencia. La lógica matemática no depende de three.js, y **no hay segundo motor matemático en JavaScript**:
el navegador recibe las matrices 4×4 de cada enlace y articulación y las aplica tal cual (el test de
navegador comprueba que las `matrixWorld` de three.js son las del servidor, y que cada petición de pose tarda < 150 ms).

## 3. Modelo de datos (`rmc.robot` v1, JSON)

Estilo URDF para que el intercambio sea natural: **enlaces** (`links`) y **articulaciones** (`joints`, con `parent`→`child`).

```
T_padre→hijo(q) = Origen(xyz, rpy) · Movimiento(eje, q)
```
* `R`: giro de `q` rad alrededor de `axis`; `P`: traslación de `q` m a lo largo de `axis`;
  `H` (helicoidal): ambos, con `pitch` m/rad; `F`: rígida.
* `origin`: transformación fija respecto al enlace padre, `R = Rz(yaw)·Ry(pitch)·Rx(roll)` (convención URDF).
* Límites, `vmax`, `amax`, `home`, `actuator{…}`: **`null` = desconocido**; nunca se rellena con valores inventados.
* Enlace: `visual` (primitivas `box`/`cylinder`/`sphere`, o `null` = varilla automática) **independiente** de
  `inertial` (masa, CoM, tensor `[ixx, iyy, izz, ixy, ixz, iyz]` respecto al CoM con ejes paralelos al enlace,
  densidad, material, `source`: `user`/`estimated`/`repo` y las hipótesis de la estimación).
* Unidades: m, rad, kg, N, N·m, s. Mundo = sistema del enlace base.
* El archivo declara `schema: "rmc.robot"`, `version: 1`, unidades y convenciones; versiones futuras se rechazan con mensaje claro.

**Validación estructural** (`Robot.validate()`): identificadores únicos, referencias existentes, **una sola raíz**,
**componentes desconectados**, **ciclos**, **ramificaciones** y lazos cerrados (robots paralelos: no soportados todavía,
se explica), ejes nulos, límites incoherentes, posición de referencia fuera de límites, tensores de inercia no físicos
(simétrico, semidefinido positivo, desigualdad triangular), tipos no soportados. Un robot con errores **no se analiza**; la
interfaz muestra el motivo. Las operaciones estructurales del editor (`ops`) siempre devuelven un robot válido
(p. ej. al quitar una articulación la siguiente absorbe su transformación, de modo que la pose de referencia no cambia).

**Tipos de articulación.** Implementadas como simples: R, P, H, F. **C, S y plana** son *compuestas*: el constructor las
añade expandidas en articulaciones simples (C = R+P coaxiales; S = 3 R concurrentes Z-Y-X, singular en pitch ±π/2;
plana = P+P+R) y las marca con `group`. Declararlas como tipo único se rechaza con una explicación.

## 4. Cinemática genérica (`rmc.robot.kinematics.Chain`)

* FK por producto de transformaciones; no se impone DH (el RRP del repositorio se importa **desde su tabla DH**:
  `A_i(q) = M_i(q)·A_i(0)`, ver `templates.rrp_reference`).
* Jacobiano geométrico `J = [v; ω]` (6×n, mundo, origen de la punta): `R: [z×(p−o); z]`, `P: [z; 0]`, `H: [z×(p−o)+h·z; z]`.
* Singularidades: SVD del bloque de posición; singular si `rango < min(3,n)` o `σ_min/σ_max < 1e-3`; se da la dirección sin movimiento.
* IK **numérica** (mínimos cuadrados amortiguados, región de confianza, reinicios, posición o pose). Veredictos
  `reachable` / `limits` / `no_convergence`. **`no_convergence` no demuestra que el punto sea inalcanzable**; la
  respuesta lo dice. La IK cerrada solo existe para el RRP original (`rmc.kinematics`).
* Espacio de trabajo: muestreo Monte-Carlo dentro de los límites **definidos**. Una prismática sin límites no se muestrea
  (error explicado); una revoluta sin límites se muestrea en ±π y se informa como decisión de muestreo, no como límite.

## 5. Dinámica genérica (`rmc.robot.dynamics`)

RNEA recursivo en ejes del mundo, válido para R/P/H/F con ejes y offsets arbitrarios; `M(q)` por columnas,
`g(q)`, `C·q̇`, dinámica directa. **Hipótesis mostradas siempre:** sólidos rígidos, articulaciones ideales,
**sin fricción, sin inercia de rotor/reductor, sin modelo de actuador, sin cargas externas** (los campos del actuador se
guardan pero todavía no se usan). `dynamics_availability()` exige masa, CoM e inercia físicos en **todo** enlace móvil y
lista lo que falta; sin eso no se calcula ningún número. Un efector sin datos se trata como carga nula y se declara.
Estados: `calculado` (datos definidos), `estimado` (hay datos marcados `estimated`), `no_disponible`.

## 6. Visor 3D dual

Dos representaciones **sobre los mismos grupos de marco**: *Comercial* (materiales PBR, entorno de estudio procedimental,
sombras, tapas y aros) y *Clásico didáctico* (colores planos con aristas, ejes y sistemas de referencia). El cambio
solo conmuta la visibilidad de las capas; no toca ninguna transformación (comprobado en el test de navegador). La
apariencia (colores de cuerpo/acento, color por enlace) se guarda en `appearance` sin tocar el modelo matemático.

## 7. Biblioteca, persistencia e intercambio

* Plantillas: RRP (datos del repositorio, límites **provisionales** y marcados), cartesiano PPP, cilíndrico RPP,
  esférico RRP, SCARA RRPR, articulado RRR y 6R, planar 2R, cadena vacía. Las no-RRP son **ejemplos didácticos**
  (dimensiones y recorridos de ejemplo, sin datos dinámicos).
* Guardar / duplicar / abrir / borrar configuraciones (almacenamiento local del navegador), deshacer/rehacer,
  autoguardado del robot actual, comparación de robots (GDL, tipo, alcance, masa, estado dinámico).
* JSON nativo (ida y vuelta sin pérdidas, probado). **URDF parcial**: enlaces con primitivas, inercial, articulaciones
  R/P/F con `origin`, `axis`, `limit`. Se **avisa** de lo que no se puede representar (radio interior de cilindros,
  `home`, campos `limit` que URDF exige y no se inventan, helicoidales) y se rechaza lo no soportado (mallas se omiten con aviso,
  `floating`/`planar`, árboles ramificados se marcan como no seriales). No se afirma compatibilidad completa con URDF.

## 8. Verificación

`tests/test_robot_*.py`, `tests/test_rmcsim_robotapi.py`, `tests/web/builder_e2e.mjs`:

| Comprobación | Resultado |
|---|---|
| RRP genérico = `ArmKinematics` (FK, Jacobiano) en 60 configuraciones | < 1e-12 |
| RRP genérico = `ArmDynamics` (τ, M, g, C q̇) en 40 movimientos | < 1e-8 |
| Fórmulas cerradas: cartesiano, cilíndrico, esférico, SCARA (posición y orientación), articulado, helicoidal | exacto |
| Jacobiano vs diferencias finitas en 12 robots aleatorios (R/P/H, ejes y offsets arbitrarios) | < 1e-6 |
| IK numérica recupera objetivos alcanzables (robots 6R aleatorios); veredicto `limits` y `no_convergence` | OK |
| Dinámica en robots aleatorios: M simétrica y definida positiva, `g = ∂U/∂q`, `forward∘inverse = id`, balance de potencia | OK |
| Péndulo y prismática vertical contra la fórmula | exacto |
| Estructura: desconectado, ciclo, ramificación, lazo, ejes nulos, límites, inercias no físicas, tipos | detectado y explicado |
| Edición: insertar no mueve el robot; quitar absorbe offsets; mover/duplicar conservan validez | OK |
| JSON ida y vuelta; URDF ida y vuelta (FK e inercial); entradas hostiles (DOCTYPE/ENTITY, XML roto) | OK |
| API: mismos números que `rmc`; solo local (Host/Origin) | OK |
| Navegador: matrices de three.js = servidor; cambio de apariencia no mueve nada; construir R-R-P desde cero; datos inválidos bloquean con mensaje; persistencia; import/export | OK |

El RRP original sigue pasando toda su batería (`tests/test_*`, `tests/test_rmcsim_*`, `tests/web/e2e.mjs`).

## 8b. Movimiento y programación sobre cualquier robot

* `rmc.robot.motion.RobotPlanner` genera `Timeline` (t, q, q̇, q̈, p, matrices de cada eslabón, y τ si procede) para movimientos
  articulares, a un punto (IK, interpolación articular) y en **recta cartesiana** (perfil quíntico, IK con arranque en caliente).
  Un plan inválido se **rechaza** con categoría `limits | no_convergence | singular | request`; nunca se recorta.
* Velocidades: si `vmax` está definido se usa; si no, un ritmo de demostración (R/H 1 rad/s, P 0,25 m/s) y el resultado lo
  declara en `meta.speed_basis = "demo"`. Es una decisión de planificación, no un dato del robot.
* τ(t) es la **dinámica inversa de la trayectoria de referencia** y solo se calcula con datos físicos completos
  (`tau_status`: `calculado | no_disponible`). No es una simulación en lazo cerrado.
* q̇ y q̈ de las rectas cartesianas salen de `np.gradient` sobre las muestras (no analíticos).
* `rmcsim.robotprogram` ejecuta programas del alumno con la misma API para cualquier robot (`arm.dof`, `arm.limits`,
  `arm.move_j/move_to/move_l`, `arm.ik`, `arm.check`, `arm.well_conditioned()`, `kin`, `dyn`) con el mismo sandbox del simulador RRP.
  `dyn` falla con un mensaje claro si faltan masas/inercias. Ejemplos en `src/rmcsim/examples_generic/`.
* Endpoints: `POST /api/robot/move`, `POST /api/robot/program`, `GET /api/robot/examples`.
* Interfaz: pestañas **Movimiento** y **Programación** (ejecutar, pausa, paso, detener, variables, salida, marcas 3D) con
  gráficas q(t), q̇(t), p(t), τ(t) y cursor sincronizado con el visor.

## Acabado «Industrial»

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

## 9. Qué está hecho y qué falta

| Prioridad | Hecho | Parcial / limitado | Pendiente |
|---|---|---|---|
| **P0** | Auditoría, arquitectura genérica, modelo configurable, constructor serial, R/P/F, enlaces parametrizables, visor dual, RRP conservado | La geometría "funcional" es la cinemática; la visual son primitivas, no CAD | — |
| **P1** | Helicoidal; compuestas C/S/plana (expandidas); biblioteca local; FK/IK/Jacobiano genéricos; marcos del mundo y por enlace; espacio de trabajo; parámetros físicos + estimador explícito; RNEA genérico | Marcos *relativos* entre enlaces no se muestran; IK solo numérica; biblioteca solo en el navegador | Importar GLTF/CAD |
| **P2** | JSON/URDF (subconjunto); comparación básica; indicadores honestos de disponibilidad | Actuadores/fricción/cargas: se guardan pero **no** entran en la dinámica | Retos y autocompletado/ayuda contextual sobre robots genéricos (la programación, las trayectorias y las gráficas ya son genéricas, §8b), mapa de singularidades, errores de orientación, análisis dinámico completo (energía, par vs trayectoria) |
| **P3** | — | El esquema ya permite `parent/child` en árbol | Robots paralelos, programación visual, control avanzado, integraciones |

Limitaciones a tener presentes: el modo comercial es procedimental (cilindros/cajas con PBR), no carcasas de catálogo;
los límites del RRP son provisionales (el repositorio no los documenta); las plantillas no-RRP no son robots reales;
toda estimación de masa/inercia es solo eso (queda marcada `estimated` y propaga el estado "estimado" a la dinámica).

## 10. Uso

```bash
rmc-sim          # o doble clic en Simulador.bat / .command / simulador.sh
# abrir http://127.0.0.1:8765/builder.html   (enlace "Constructor de robots →" en la barra del simulador)
```

API (JSON, sin estado, solo `127.0.0.1`): `GET /api/robot/templates`; `POST /api/robot/{template,validate,analyze,edit,ik,workspace,dynamics,estimate,compare,import,export}`.
