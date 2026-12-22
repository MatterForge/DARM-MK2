
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import TextBox, Button

L1 = 1.0
L2 = 1.0

# Initial START position
start_x = 1.0
start_y = 0.5

# Initial FINISH position
finish_x = 0.5
finish_y = 1.5

# Animation state
current_x = start_x
current_y = start_y

# ------------------------------------------------
# FIGURE
# ------------------------------------------------

fig, ax = plt.subplots(figsize=(9, 7))
plt.subplots_adjust(bottom=0.32, right=0.95)

ax.set_xlim(-2, 2)
ax.set_ylim(-2, 2)
ax.set_aspect("equal")
ax.grid()

ax.set_title("Live Inverse Kinematics - 2 Link Robot")
ax.set_xlabel("X position")
ax.set_ylabel("Y position")

link1, = ax.plot([], [], 'bo-', linewidth=4, label="Link 1")
link2, = ax.plot([], [], 'ro-', linewidth=4, label="Link 2")
target, = ax.plot([], [], 'g*', markersize=15, label="Target")

ax.legend(loc="upper right")

# ------------------------------------------------
# INPUT BOXES
# ------------------------------------------------

# START coordinates
ax_sx = plt.axes([0.10, 0.22, 0.12, 0.05])
ax_sy = plt.axes([0.27, 0.22, 0.12, 0.05])

# FINISH coordinates
ax_fx = plt.axes([0.52, 0.22, 0.12, 0.05])
ax_fy = plt.axes([0.69, 0.22, 0.12, 0.05])

box_sx = TextBox(ax_sx, "Start X ", initial=str(start_x))
box_sy = TextBox(ax_sy, "Start Y ", initial=str(start_y))

box_fx = TextBox(ax_fx, "Finish X ", initial=str(finish_x))
box_fy = TextBox(ax_fy, "Finish Y ", initial=str(finish_y))

# Update button
ax_button = plt.axes([0.40, 0.10, 0.20, 0.07])
button = Button(ax_button, "Update Target")

# ------------------------------------------------
# UPDATE TARGET VALUES
# ------------------------------------------------

def update_target(event):

    global start_x, start_y
    global finish_x, finish_y
    global current_x, current_y

    try:
        start_x = float(box_sx.text)
        start_y = float(box_sy.text)

        finish_x = float(box_fx.text)
        finish_y = float(box_fy.text)

        # Restart movement from the new START position
        current_x = start_x
        current_y = start_y

        print("Target positions updated!")

    except ValueError:
        print("Please enter valid numerical values.")

button.on_clicked(update_target)

# ------------------------------------------------
# INVERSE KINEMATICS
# ------------------------------------------------

def inverse_kinematics(x, y):

    cos_t2 = (
        x**2 + y**2 - L1**2 - L2**2
    ) / (2 * L1 * L2)

    # Check if target is reachable
    if cos_t2 < -1 or cos_t2 > 1:
        return None

    cos_t2 = np.clip(cos_t2, -1, 1)

    t2 = np.arccos(cos_t2)

    t1 = np.arctan2(y, x) - np.arctan2(
        L2 * np.sin(t2),
        L1 + L2 * np.cos(t2)
    )

    return t1, t2

# ------------------------------------------------
# ANIMATION
# ------------------------------------------------

def update(frame):

    global current_x, current_y

    # Smooth movement from START to FINISH
    alpha = frame / 100

    target_x = start_x + alpha * (finish_x - start_x)
    target_y = start_y + alpha * (finish_y - start_y)

    # Inverse kinematics
    angles = inverse_kinematics(target_x, target_y)

    target.set_data([target_x], [target_y])

    if angles is None:
        ax.set_title("Target unreachable!")
        return link1, link2, target

    t1, t2 = angles

    # Forward kinematics
    x1 = L1 * np.cos(t1)
    y1 = L1 * np.sin(t1)

    x2 = x1 + L2 * np.cos(t1 + t2)
    y2 = y1 + L2 * np.sin(t1 + t2)

    # Update robot
    link1.set_data([0, x1], [0, y1])
    link2.set_data([x1, x2], [y1, y2])

    ax.set_title(
        f"Live Inverse Kinematics | "
        f"Target: ({target_x:.2f}, {target_y:.2f})"
    )

    return link1, link2, target

# ------------------------------------------------
# START ANIMATION
# ------------------------------------------------

animation = FuncAnimation(
    fig,
    update,
    frames=101,
    interval=20,
    blit=False,
    repeat=True,
    cache_frame_data=False
)

plt.show()
