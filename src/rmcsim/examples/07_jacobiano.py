# 7. Jacobiano: velocidad del efector a partir de velocidades articulares
q = np.array([0.3, 0.2, 0.1])
arm.move_j(q)
qd = np.array([0.2, -0.1, 0.05])  # rad/s, rad/s, m/s
J = arm.jacobian()
v = J @ qd  # velocidad lineal del efector (m/s)
print("v = J qd =", v)

dt = 1e-4  # comprobación numérica con la cinemática directa
v_num = (kin.position(q + qd * dt) - kin.position(q)) / dt
print("diferencia finita =", v_num)
print("error =", np.linalg.norm(v - v_num))
