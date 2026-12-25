
from sys import path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# -----------------------------
# ROBOT CONFIGURATION
# -----------------------------

L1 = 1.0  # meters
L2 = 1.0  # meters


# -----------------------------
# INVERSE KINEMATICS
# -----------------------------

def inverse_kinematics(x, y):

    cos_theta2 = (
        x**2 + y**2 - L1**2 - L2**2
    ) / (2 * L1 * L2)

    if abs(cos_theta2) > 1:
        raise ValueError("Target outside workspace")

    theta2 = np.arccos(cos_theta2)

    theta1 = np.arctan2(y, x) - np.arctan2(
        L2 * np.sin(theta2),
        L1 + L2 * np.cos(theta2)
    )

    return theta1, theta2


# -----------------------------
# FORWARD KINEMATICS
# -----------------------------

def forward_kinematics(theta1, theta2):

    x1 = L1 * np.cos(theta1)
    y1 = L1 * np.sin(theta1)

    x2 = x1 + L2 * np.cos(theta1 + theta2)
    y2 = y1 + L2 * np.sin(theta1 + theta2)

    return x1, y1, x2, y2


# -----------------------------
# DRAWING PATH
# -----------------------------

square = [
    # House roof
    (0.1, 0.7),
    (0.5, 1.0),
    (0.9, 0.7),
    (0.1, 0.7),

    # House walls
    (0.1, 0.2),
    (0.9, 0.2),
    (0.9, 0.7),

    # Door
    (0.4, 0.2),
    (0.4, 0.5),
    (0.6, 0.5),
    (0.6, 0.2),

    # Window
    (0.7, 0.6),
    (0.8, 0.6),
    (0.8, 0.5),
    (0.7, 0.5),
    (0.7, 0.6),
    (0.1, 0.7)
]



def generate_path(waypoints, spacing=0.01):

    path = []

    for i in range(len(waypoints) - 1):

        start = np.array(waypoints[i])
        end = np.array(waypoints[i + 1])

        # Calculate length of this line
        distance = np.linalg.norm(end - start)

        # Determine number of points based on distance
        num_points = int(np.ceil(distance / spacing))

        # Generate equally spaced points
        x = np.linspace(
            start[0], end[0],
            num_points,
            endpoint=False
        )

        y = np.linspace(
            start[1], end[1],
            num_points,
            endpoint=False
        )

        path.extend(zip(x, y))

    path.append(waypoints[-1])

    return np.array(path)

path = generate_path(square, spacing=0.005)

# -----------------------------
# CALCULATE JOINT ANGLES
# -----------------------------

joint_angles = []

for x, y in path:

    theta1, theta2 = inverse_kinematics(x, y)

    joint_angles.append((theta1, theta2))


# -----------------------------
# SET UP ANIMATION
# -----------------------------

fig, ax = plt.subplots(figsize=(7, 7))

ax.set_xlim(-2.2, 2.2)
ax.set_ylim(-2.2, 2.2)

ax.set_aspect('equal')
ax.grid(True)

ax.set_title("SCARA Robot Simulation")
ax.set_xlabel("X (meters)")
ax.set_ylabel("Y (meters)")

# Robot links
link1, = ax.plot([], [], 'bo-', linewidth=5)
link2, = ax.plot([], [], 'ro-', linewidth=5)

# End effector trail
trail, = ax.plot([], [], 'g-', linewidth=2)

# Drawing target
ax.plot(
    path[:, 0],
    path[:, 1],
    'k--',
    alpha=0.3,
    label="Target path"
)

ax.legend()


def update(frame):

    theta1, theta2 = joint_angles[frame]

    x1, y1, x2, y2 = forward_kinematics(
        theta1, theta2
    )

    # Update first link
    link1.set_data([0, x1], [0, y1])

    # Update second link
    link2.set_data([x1, x2], [y1, y2])

    # Update drawing trail
    trail.set_data(
        path[:frame+1, 0],
        path[:frame+1, 1]
    )

    return link1, link2, trail


animation = FuncAnimation(
    fig,
    update,
    frames=len(path),
    interval=12,
    blit=True,
    repeat=True
)

plt.show()
