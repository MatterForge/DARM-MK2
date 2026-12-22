import numpy as np
import matplotlib.pyplot as plt

# Link lengths
L1 = 2.0
L2 = 2.0

# Target position
target_x = 1.5
target_y = 1.5

# Calc second joint angle
cos_theta2 = (
    target_x**2 + target_y**2 - L1**2 - L2**2
) / (2 * L1 * L2)

theta2 = np.arccos(cos_theta2)

# Calc first joint angle
theta1 = np.arctan2(target_y, target_x) - np.arctan2(
    L2 * np.sin(theta2),
    L1 + L2 * np.cos(theta2)
)

# Convert Radians to degrees
theta1 = np.degrees(theta1)
theta2 = np.degrees(theta2)

print(f"Joint 1 angle: {theta1:.2f} degrees")
print(f"Joint 2 angle: {theta2:.2f} degrees")

# Convert angles to radians
t1 = np.radians(theta1)
t2 = np.radians(theta2)

# Calculate joint positions
x1 = L1 * np.cos(t1)
y1 = L1 * np.sin(t1)

x2 = x1 + L2 * np.cos(t1 + t2)
y2 = y1 + L2 * np.sin(t1 + t2)



# Draw robot
plt.figure(figsize=(6, 6))

plt.plot([0, x1], [0, y1], 'bo-', linewidth=4)
plt.plot([x1, x2], [y1, y2], 'ro-', linewidth=4)

# Target
plt.scatter(target_x, target_y, color='green',
            marker='*', s=200, label='Target')

plt.xlabel("X position (meters)")
plt.ylabel("Y position (meters)")
plt.title("Inverse Kinematics - Robot Reaching")

plt.xlim(-2, 2)
plt.ylim(-2, 2)

plt.grid()
plt.axis("equal")
plt.legend()
plt.show()