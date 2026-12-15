# 1. Mover las articulaciones una a una
# arm.q = (q1, q2, q3): rad, rad, m. HOME es (0, 0, 0).
arm.move_j([0.6, 0.0, 0.0])  # solo q1
arm.move_j([0.6, -0.5, 0.0])  # ahora q2
arm.move_j([0.6, -0.5, 0.4])  # y q3 (prismática)
print("q =", arm.q)
print("efector =", arm.position())
arm.home()
