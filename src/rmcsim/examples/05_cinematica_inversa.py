# 5. Cinemática inversa: soluciones alternativas y objetivos imposibles
objetivo = np.array([-1.15, -1.15, 2.15])

# kin.inverse devuelve TODAS las soluciones matemáticas (hasta 4)
for k, q in enumerate(kin.inverse(objetivo)):
    ok = all(lo <= v <= hi for v, (lo, hi) in zip(q, arm.limits))
    print(k, np.round(q, 3), "dentro de límites" if ok else "fuera de límites")

print("estado:", arm.check(objetivo))
arm.move_to(objetivo)  # elige la solución admisible más cercana

# Un punto dentro del cilindro prohibido alrededor del eje de q1
try:
    arm.move_to(np.array([0.0, -0.2, 1.0]))
except TargetError as e:
    print("categoría:", e.category)
    print("mensaje:", e)
