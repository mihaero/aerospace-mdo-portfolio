import matplotlib.pyplot as plt
import numpy as np

# 1. Set our aircraft constants
rho = 1.225  # Air density at sea level (kg/m^3)
area = 15.0  # Wing area (m^2)
cl = 0.8  # Lift coefficient

# 2. Create a list of speeds from 20 to 100 m/s
speeds = np.linspace(20, 100, 9)

# 3. Calculate Lift for ALL speeds in one single line!
lifts = 0.5 * rho * (speeds**2) * area * cl

# 4. Plot Speed vs. Lift
plt.plot(speeds, lifts, marker="o")
plt.title("Wing Lift vs. Airspeed")
plt.xlabel("Airspeed (m/s)")
plt.ylabel("Lift Force (N)")
plt.grid(True)
plt.show()
