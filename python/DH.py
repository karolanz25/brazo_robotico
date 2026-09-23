import numpy as np
import roboticstoolbox as rtb
import matplotlib.pyplot as plt

# 1. Definición del modelo cinemático
l1 = 0.10
l2 = 0.08
l3 = 0.08
l4 = 0.05

robot = rtb.DHRobot([
    rtb.RevoluteDH(d=l1, a=0, alpha=np.pi/2),   
    rtb.RevoluteDH(d=0, a=l2, alpha=0),          
    rtb.RevoluteDH(d=0, a=l3, alpha=0),          
    rtb.RevoluteDH(d=0, a=l4, alpha=0)           
], name="BrazoRobotico_4DOF")

# 2. Configuración de la postura articular inicial
q_inicial = np.array([0.0, 0.0, np.pi/2, 0.0])

# 3. Creación y renderizado de la figura
# Configurar interactive mode evita que la ejecución se quede congelada en algunos IDEs
plt.ion()
fig = plt.figure(figsize=(8, 8))

# Dibujar el robot especificando el backend de pyplot
robot.plot(q_inicial, backend='pyplot', fig=fig)

# Mantener la ventana interactiva abierta
plt.show(block=True)