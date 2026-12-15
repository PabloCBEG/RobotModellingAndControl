# Condicionamiento del Jacobiano a lo largo de un movimiento articular
# kin es el motor cinemático genérico: kin.singularity(q) da rango, σ y manipulabilidad.
arm.move_j(arm.well_conditioned())
q0 = arm.q
q1 = arm.q
q1[-1] = q1[-1] + 0.4
for k in range(5):
    q = q0 + (q1 - q0) * k / 4
    s = kin.singularity(q)
    print("k =", k, "rango", s["rank"], "singular", s["singular"])
arm.move_j(q1)
arm.home()
