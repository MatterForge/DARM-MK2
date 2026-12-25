import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider

# -----------------------------
# ROBOT PARAMETERS
# -----------------------------

L1 = 10
L2 = 10

# Initial joint angles (degrees)
theta1 = 30
theta2 = 60


# -----------------------------
# FORWARD KINEMATICS
# -----------------------------

def forward_kinematics(theta1, theta2):

    # Convert degrees to radians
    t1 = np.radians(theta1)
    t2 = np.radians(theta2)

    # First joint position
    x1 = L1 * np.cos(t1)
    y1 = L1 * np.sin(t1)

    # End effector position
    x2 = x1 + L2 * np.cos(t1 + t2)
    y2 = y1 + L2 * np.sin(t1 + t2)

    return x1, y1, x2, y2


# -----------------------------
# CREATE FIGURE
# -----------------------------

fig, ax = plt.subplots()

plt.subplots_adjust(bottom=0.30)

ax.set_xlim(-22, 22)
ax.set_ylim(-22, 22)

ax.set_aspect('equal')
ax.grid(True)

ax.set_xlabel("X Position (cm)")
ax.set_ylabel("Y Position (cm)")

ax.set_title("Two-Link Robotic Arm")


# -----------------------------
# DRAW ROBOT
# -----------------------------

x1, y1, x2, y2 = forward_kinematics(theta1, theta2)

arm, = ax.plot(
    [0, x1, x2],
    [0, y1, y2],
    'o-',
    linewidth=5,
    markersize=10
)

endpoint, = ax.plot(x2, y2, 'ro')


# -----------------------------
# DISPLAY COORDINATES
# -----------------------------

info = ax.text(
    0.02, 0.96,
    "",
    transform=ax.transAxes,
    verticalalignment='top'
)


# -----------------------------
# SLIDERS
# -----------------------------

ax_theta1 = plt.axes([0.20, 0.16, 0.65, 0.03])
ax_theta2 = plt.axes([0.20, 0.10, 0.65, 0.03])

slider1 = Slider(
    ax_theta1,
    'Theta 1',
    -180,
    180,
    valinit=theta1
)

slider2 = Slider(
    ax_theta2,
    'Theta 2',
    -180,
    180,
    valinit=theta2
)


# -----------------------------
# UPDATE ROBOT
# -----------------------------

def update(val):

    t1 = slider1.val
    t2 = slider2.val

    x1, y1, x2, y2 = forward_kinematics(t1, t2)

    arm.set_data(
        [0, x1, x2],
        [0, y1, y2]
    )

    endpoint.set_data([x2], [y2])

    info.set_text(
        f"Theta 1: {t1:.1f} deg\n"
        f"Theta 2: {t2:.1f} deg\n"
        f"X: {x2:.2f} cm\n"
        f"Y: {y2:.2f} cm"
    )

    fig.canvas.draw_idle()


slider1.on_changed(update)
slider2.on_changed(update)

update(None)

plt.show()