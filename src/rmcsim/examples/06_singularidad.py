# 6. Acercarse a una singularidad
# det J = -(L3A + q3) * (L2 cos q2 - (L3A + q3) sin q2); se anula si q3 -> -1.
for q3 in [0.0, -0.5, -0.8, -0.89]:
    arm.move_j([0.0, 0.3, q3])
    J = arm.jacobian()
    print(f"q3={q3:+.2f}  det J={np.linalg.det(J):+.4f}  cond={np.linalg.cond(J):.1f}")
# q3 = -0.9 es el límite provisional de la carrera: det J ya es muy pequeño.
