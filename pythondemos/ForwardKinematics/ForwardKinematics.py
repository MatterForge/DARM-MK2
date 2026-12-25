import numpy as np
import matplotlib.pyplot as plt

# Link lengths (meters)
L1 = 1.0
L2 = 1.0

# Joint angles (degrees)
theta1 = 10
theta2 = 80

# Convert degrees to radians
theta1 = np.radians(theta1)
theta2 = np.radians(theta2)


# First joint position
x1 = L1 * np.cos(theta1)
y1 = L1 * np.sin(theta1)

# End effector position
x2 = x1 + L2 * np.cos(theta1 + theta2)
y2 = y1 + L2 * np.sin(theta1 + theta2)

print("Joint 1:", x1, y1)
print("End effector:", x2, y2)


plt.figure(figsize=(6,6))

# Draw first link
plt.plot([0, x1], [0, y1], 'bo-', linewidth=4)

# Draw second link
plt.plot([x1, x2], [y1, y2], 'ro-', linewidth=4)

# Draw end effector
plt.scatter(x2, y2, color='green', s=100)

plt.xlim(-2, 2)
plt.ylim(-2, 2)

plt.xlabel("X position")
plt.ylabel("Y position")
plt.title("Two-Link Robot Arm")

plt.grid()
plt.axis("equal")
plt.show()