import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider

# =====================================
# ROBOT PARAMETERS
# =====================================

L1 = 100.0
L2 = 100.0

theta1_initial = 0
theta2_initial = 0


# =====================================
# FORWARD KINEMATICS
# ABSOLUTE JOINT ANGLES
# =====================================

def forward_kinematics(theta1, theta2):

    t1 = np.radians(theta1)
    t2 = np.radians(theta2)

    # First link endpoint
    x1 = L1 * np.cos(t1)
    y1 = L1 * np.sin(t1)

    # Second link endpoint
    # IMPORTANT: theta2 is absolute!
    x2 = x1 + L2 * np.cos(t2)
    y2 = y1 + L2 * np.sin(t2)

    return x1, y1, x2, y2


# =====================================
# FIGURE
# =====================================

fig, ax = plt.subplots(figsize=(8, 8))

plt.subplots_adjust(bottom=0.30)

ax.set_xlim(-220, 220)
ax.set_ylim(-220, 220)

ax.set_aspect("equal")
ax.grid(True)

ax.set_xlabel("X Position (cm)")
ax.set_ylabel("Y Position (cm)")

ax.set_title("Independent Absolute-Angle Robot")


# =====================================
# INITIAL ROBOT POSITION
# =====================================

x1, y1, x2, y2 = forward_kinematics(
    theta1_initial,
    theta2_initial
)

arm, = ax.plot(
    [0, x1, x2],
    [0, y1, y2],
    "o-",
    linewidth=5,
    markersize=10
)

endpoint, = ax.plot(x2, y2, "ro", markersize=10)


# =====================================
# INFORMATION DISPLAY
# =====================================

info = ax.text(
    0.02,
    0.96,
    "",
    transform=ax.transAxes,
    verticalalignment="top"
)


# =====================================
# SLIDERS
# =====================================

ax_theta1 = plt.axes([0.20, 0.16, 0.65, 0.03])
ax_theta2 = plt.axes([0.20, 0.10, 0.65, 0.03])

slider1 = Slider(
    ax_theta1,
    "Motor 1 absolute angle",
    -180,
    180,
    valinit=theta1_initial
)

slider2 = Slider(
    ax_theta2,
    "Motor 2 absolute angle",
    -180,
    180,
    valinit=theta2_initial
)


# =====================================
# UPDATE ROBOT
# =====================================

def update(val):

    theta1 = slider1.val
    theta2 = slider2.val

    x1, y1, x2, y2 = forward_kinematics(
        theta1,
        theta2
    )

    arm.set_data(
        [0, x1, x2],
        [0, y1, y2]
    )

    endpoint.set_data([x2], [y2])

    info.set_text(
        f"Motor 1: {theta1:.1f} degrees\n"
        f"Motor 2: {theta2:.1f} degrees\n"
        f"Endpoint X: {x2:.1f} cm\n"
        f"Endpoint Y: {y2:.1f} cm"
    )

    fig.canvas.draw_idle()


slider1.on_changed(update)
slider2.on_changed(update)

update(None)

plt.show()