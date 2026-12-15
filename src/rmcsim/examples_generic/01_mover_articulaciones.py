# Mover cada articulación (sirve para cualquier robot)
# arm.dof, arm.joint_names y arm.limits describen el robot cargado.
arm.set_speed(0.5)
for i in range(arm.dof):
    q = arm.q
    lo, hi = arm.limits[i]
    # un pequeño paso; si hay límites definidos, nunca los rebasa
    paso = 0.3
    if hi is not None:
        paso = min(paso, (hi - q[i]) * 0.5)
    q[i] = q[i] + paso
    print("moviendo", arm.joint_names[i], "a", round(q[i], 3))
    arm.move_j(q)
arm.home()
