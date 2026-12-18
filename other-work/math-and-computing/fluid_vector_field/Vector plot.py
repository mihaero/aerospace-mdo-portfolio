import numpy as np
import matplotlib.pyplot as plt

# The values x and y as ranges of -2 to 2 with 10 values each. O.5 mm spacing comes to 9 number of points. 
x = np.linspace(-2, 2, 9)
y = np.linspace(-2, 2, 9)

# create a meshgrid for x and y
X, Y = np.meshgrid(x, y)

# U and V interms of x and y
U = 0.205 + 0.97 * X + 0.851 * Y
V = -0.509 + 0.953 * X - 0.97 * Y

# The magnitude equation
magnitude = np.sqrt(U**2 + V**2)

#The next section is the code that will plot the vector field.
# To create a figure and axis for the plot.
fig, ax = plt.subplots()
# To plot the vector field using quiver.
q = ax.quiver(X, Y, U, V, magnitude, scale=30, cmap='viridis')
plt.colorbar(q, label='Velocity Magnitude')
# To set the aspect ratio of the plot to be equal.
ax.set_aspect('equal')
# To set the grid lines for the plot.
ax.grid(True, linestyle='--', alpha=0.4)
# To set the x and y labels for the plot.
ax.set_xlabel('X (mm)')
ax.set_ylabel('Y (mm)')
# To set the title for the plot.
plt.title('Vector Field of U and V')
# To display the plot.
plt.show()

