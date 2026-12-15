# Comprobar el alcance de varios puntos antes de moverse (IK numérica)
# "no_convergence" NO demuestra que un punto sea inalcanzable: solo que la IK no lo encontró.
arm.move_j(arm.well_conditioned())
p0 = arm.position()
for dx in (0.02, 0.05, 0.1, 0.3, 1.0):
    objetivo = p0 + np.array([dx, 0.0, 0.0])
    estado = arm.check(objetivo)
    print("dx =", dx, "->", estado)
    if estado == REACHABLE:
        arm.move_to(objetivo)
        arm.mark("dx=" + str(dx))
arm.home()
