# 3. Cuadrado con movimientos lineales (interpolación cartesiana)
# arm.move_l mantiene el efector sobre una recta; arm.move_to lo mueve
# articulación a articulación (la trayectoria del efector es curva).
p0 = arm.position()
lado = 0.2
esquinas = [
    p0 + np.array([0.0, 0.0, 0.0]),
    p0 + np.array([0.0, lado, 0.0]),
    p0 + np.array([0.0, lado, -lado]),
    p0 + np.array([0.0, 0.0, -lado]),
    p0,
]
arm.set_speed(0.5)  # mitad de la velocidad máxima
for k, p in enumerate(esquinas):
    arm.move_l(p)
    arm.mark(f"v{k}")
