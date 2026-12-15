# Guía del profesor: simulador 3D del brazo RRP

## Antes de clase

1. Cada alumno (o el aula) ejecuta `rmc-sim` en su propio equipo (ver [SIMULADOR.md](SIMULADOR.md) §7).
   **No lo publiquéis en una red**: ejecuta el código que escribe el alumno.
2. Revisad los **límites y velocidades**. El enunciado del curso no da ninguno; los valores por defecto
   son didácticos (q1, q2 ∈ ±π; q3 ∈ [−0.9, 1.0] m; 1 rad/s, 1 rad/s, 0.5 m/s). Si tenéis la hoja de
   datos real, escribidlos en un `limites.json` y arrancad con `rmc-sim --config limites.json`; la interfaz
   los sigue marcando como «provisionales» (no hay forma de declararlos «documentados» sin cambiar `JointSpec.provisional`).
3. Datos que **no** están en el repositorio (y que el simulador no inventa): límites articulares, pares
   máximos, geometría CAD, herramienta/pinza y el robot completo de 6 GDL.

## Tres niveles, un mismo estado

| Modo | Para qué | Qué se ve |
|---|---|---|
| **Básico** | iniciación | deslizadores, coordenadas, IK sencilla, retos 1–3 |
| **Programación** | aprender a programar | + editor Python, ejemplos, ejecución paso a paso, variables, errores |
| **Ingeniería** | comprender el modelo | + matrices DH/T, Euler, Jacobiano, det J, elipsoide, singularidades, espacio de trabajo, IK iterativa, dinámica |

Cambiar de modo no reinicia nada: el brazo, la traza y los programas se conservan.

## Secuencia sugerida (4 sesiones)

1. **Anatomía y coordenadas** (Básico, retos 1–3). Activad *Ejes de articulación* y *Sistemas de ref.*
   Preguntas: ¿qué articulación desliza? ¿qué eje tiene q2 y hacia dónde es positivo? (clic en la articulación).
2. **Cinemática directa/inversa** (Básico→Ingeniería, retos 4 y 8). Comparad las 4 soluciones de la IK,
   cuáles violan los límites, y por qué algunos puntos no tienen solución (cilindro prohibido).
3. **Programación** (Programación, retos 5–7 y 10). Empezad con `01_articulaciones`, `02_secuencia`;
   después `03_cuadrado` (rectas) frente a `move_to` (curvas); `04_circulo`. Usad *Paso a paso* para
   relacionar cada línea con el movimiento y mirad *Variables*.
4. **Jacobiano y singularidades** (Ingeniería, reto 9). `06_singularidad` y `07_jacobiano`; elipsoide de
   velocidades; IK iterativa de Newton frente a mínimos cuadrados amortiguados cerca de q3 = −1.

## Los retos

| # | Tema | Comprobación |
|---|---|---|
| 1 | Identificar articulaciones | tipos R/R/P y haber movido cada una |
| 2 | Mover cada articulación | recorridos mínimos |
| 3 | Colocar el efector | error < 2 cm |
| 4 | FK frente a IK | posición (±1 mm) y nº de soluciones |
| 5 | Secuencia HOME→A→B→HOME | marcas `arm.mark` y estado final |
| 6 | Dibujar una circunferencia | cobertura angular ≥ 90 % a < 2 cm |
| 7 | Cuatro puntos consecutivos | orden y tolerancia 3 cm |
| 8 | Posiciones inaccesibles | tres puntos separados, no alcanzables |
| 9 | Singularidades | dos configuraciones de distinto tipo (|det J| < 1e-3) |
| 10 | Optimizar trayectoria | recorrido ≤ 1,15 × mínimo |

Cada reto tiene tres pistas que el alumno desbloquea una a una. Las soluciones no se muestran en la
interfaz; para el profesor, los parámetros ocultos están en `src/rmcsim/challenges.py` y cada reto
tiene una solución de referencia en `tests/test_rmcsim_challenges.py`. El progreso se guarda en el
navegador del alumno (no hay servidor de notas).

## Errores que verán los alumnos (y qué significan)

* **Fuera del espacio de trabajo**: no existe ninguna solución matemática de IK.
* **Configuración no admisible**: hay solución, pero viola un límite articular.
* **Singularidad**: la única solución es (casi) singular o la recta cruza una.
* **Fallo de convergencia**: solo en la IK iterativa.
* Errores de Python y de sintaxis aparecen con la línea marcada en rojo.

## Añadir material

* **Ejemplos**: dejad un `.py` en `src/rmcsim/examples/`; la primera línea (`# Título`) es el nombre mostrado.
* **Retos**: añadidlos a `public_catalog` y `check_challenge` (`challenges.py`) y su prueba.
* **Programas con el código del curso**: los programas pueden hacer `from rmc import ArmKinematics`, usar
  `kin.inverse`, `kin.jacobian`, `dyn.gravity_torque`, etc. (importaciones permitidas: `math`, `numpy`, `rmc`, `rmcsim`, `itertools`, `functools`, `dataclasses`).

## Problemas habituales

* *Pantalla en blanco*: el navegador no tiene WebGL activado o está en modo «ahorro».
* *Puerto ocupado*: `rmc-sim --port 9000`.
* *«Error del servidor» en la consola de la app*: mirad el terminal donde corre `rmc-sim`.
* *El programa se queda calculando*: hay límites de 400 000 líneas y 20 s de cálculo; el bucle infinito se aborta con un mensaje.
