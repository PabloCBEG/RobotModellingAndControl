# 2. Secuencia de puntos con marcas
# arm.move_to: interpolación articular hasta un punto cartesiano.
home = arm.position()
A = home + np.array([0.2, 0.0, -0.1])
B = home + np.array([0.0, 0.2, 0.0])

arm.move_to(A)
arm.mark("A")
arm.move_to(B)
arm.mark("B")
arm.home()
