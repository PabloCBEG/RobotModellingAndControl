# Cuadrado en el plano horizontal a la altura actual (movimientos en línea recta)
# Si el robot no llega a algún vértice, el programa se detiene y explica por qué.
arm.move_j(arm.well_conditioned())  # partir de una postura no singular
p0 = arm.position()
lado = 0.06
arm.set_speed(0.6)
vertices = [(lado, 0, 0), (lado, lado, 0), (0, lado, 0), (0, 0, 0)]
for k, d in enumerate(vertices):
    arm.move_l(p0 + np.array(d))
    arm.mark("v" + str(k))
print("tiempo y posición final:", arm.position().round(3))
