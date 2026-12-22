
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# -------------------------
# 1. Robot configuration
# -------------------------

L1 = 1.0
L2 = 1.0

# Starting joint angles
start_theta1 = 0
start_theta2 = 0

# Final joint angles
end_theta1 = 120
end_theta2 = -60

# -------------------------
# 2. Create the figure
# -------------------------

fig, ax = plt.subplots(figsize=(6, 6))

ax.set_xlim(-2, 2)
ax.set_ylim(-2, 2)

ax.set_xlabel("X position (meters)")
ax.set_ylabel("Y position (meters)")
ax.set_title("Animated Two-Link Robot Arm")

ax.grid()
ax.set_aspect("equal")

# Create robot links
link1, = ax.plot([], [], 'bo-', linewidth=4)
link2, = ax.plot([], [], 'ro-', linewidth=4)

# -------------------------
# 3. Animation function
# -------------------------

def update(frame):

    # Progress from 0 to 1
    alpha = frame / 100

    # Interpolate joint angles
    theta1 = start_theta1 + alpha * (
        end_theta1 - start_theta1
    )

    theta2 = start_theta2 + alpha * (
        end_theta2 - start_theta2
    )

    # Convert to radians
    t1 = np.radians(theta1)
    t2 = np.radians(theta2)

    # Forward kinematics
    x1 = L1 * np.cos(t1)
    y1 = L1 * np.sin(t1)

    x2 = x1 + L2 * np.cos(t1 + t2)
    y2 = y1 + L2 * np.sin(t1 + t2)

    # Update first link
    link1.set_data([0, x1], [0, y1])

    # Update second link
    link2.set_data([x1, x2], [y1, y2])

    return link1, link2

# -------------------------
# 4. Run animation
# -------------------------

animation = FuncAnimation(
    fig,
    update,
    frames=101,
    interval=20,
    blit=True,
    repeat=True
)

plt.show()
