import numpy as np
import roboticstoolbox as rtb
import matplotlib.pyplot as plt

# 1. --- DEFINICIÓN DE LONGITUDES SEGÚN EL DIAGRAMA ---
# Ajusta estos valores en metros según las dimensiones físicas de tu brazo
l1 = 0.08  # Altura de la base al eje 2
l2 = 0.10  # Longitud del eslabón 2/3 (hombro)
l3 = 0.10  # Longitud del eslabón 3/4 (codo)
l4 = 0.06  # Longitud del eslabón 4/5 (muñeca)
a4 = 0.04  # Distancia hasta el efector final / pinza

# 2. --- CONSTRUCCIÓN DEL ROBOTO DE 5-DOF ---
# Parámetros Denavit-Hartenberg [theta, d, a, alpha]
robot = rtb.DHRobot([
    rtb.RevoluteDH(d=l1, a=0.0, alpha=np.pi/2),   # J1: Rotación de base (Yaw)
    rtb.RevoluteDH(d=0.0, a=l2, alpha=0.0),        # J2: Articulación de hombro
    rtb.RevoluteDH(d=0.0, a=l3, alpha=0.0),        # J3: Articulación de codo
    rtb.RevoluteDH(d=0.0, a=l4, alpha=0.0),        # J4: Articulación de muñeca
    rtb.RevoluteDH(d=0.0, a=a4, alpha=0.0)         # J5: Orientación / Pinza
], name="BrazoRobotico_5DOF")

print(robot)

# 3. --- POSTURA ARTICULAR INICIAL (5 ángulos en radianes) ---
#q_inicial = np.array([0.0, np.pi/6, -np.pi/4, np.pi/6, 0.0])
q_inicial = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

# 4. --- VISUALIZACIÓN GRÁFICA ---
plt.ion()
fig = plt.figure(figsize=(8, 8))
robot.plot(q_inicial, backend='pyplot', fig=fig)
plt.show(block=True)
