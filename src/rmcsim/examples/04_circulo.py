# 4. Circunferencia en el plano z = 2 m (como la tarea A5 del curso)
centro = np.array([-1.3, -1.3, 2.0])
radio = 0.3
n = 36
puntos = [
    centro + radio * np.array([math.cos(2 * math.pi * k / n), math.sin(2 * math.pi * k / n), 0.0])
    for k in range(n + 1)
]
arm.move_to(puntos[0])  # llegar al borde (interpolación articular)
arm.move_path(puntos[1:], linear=True)  # y recorrerla con rectas cortas
