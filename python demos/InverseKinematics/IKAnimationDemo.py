
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

L1 = 1.0
L2 = 1.0

# START target position
start_x = 1.0
start_y = 0.5

# FINISH target position
finish_x = 0.5
finish_y = 1.5

fig, ax = plt.subplots(figsize=(6, 6))

ax.set_xlim(-2, 2)
ax.set_ylim(-2, 2)
ax.set_aspect("equal")
ax.grid()

ax.set_title("Inverse Kinematics - Start to Finish")
ax.set_xlabel("X position")
ax.set_ylabel("Y position")

link1, = ax.plot([], [], 'bo-', linewidth=4)
link2, = ax.plot([], [], 'ro-', linewidth=4)
target, = ax.plot([], [], 'g*', markersize=15)

def update(frame):

    # 1. Move target from START to FINISH
    alpha = frame / 100

    target_x = start_x + alpha * (finish_x - start_x)
    target_y = start_y + alpha * (finish_y - start_y)

    # 2. INVERSE KINEMATICS
    # Calculate second joint angle
    cos_t2 = (
        target_x**2 + target_y**2
        - L1**2 - L2**2
    ) / (2 * L1 * L2)

    cos_t2 = np.clip(cos_t2, -1, 1)

    t2 = np.arccos(cos_t2)

    # Calculate first joint angle
    t1 = np.arctan2(target_y, target_x) - np.arctan2(
        L2 * np.sin(t2),
        L1 + L2 * np.cos(t2)
    )

    # 3. FORWARD KINEMATICS
    # Convert calculated angles into joint positions
    x1 = L1 * np.cos(t1)
    y1 = L1 * np.sin(t1)

    x2 = x1 + L2 * np.cos(t1 + t2)
    y2 = y1 + L2 * np.sin(t1 + t2)

    # 4. Update robot links
    link1.set_data([0, x1], [0, y1])
    link2.set_data([x1, x2], [y1, y2])

    # 5. Update target
    target.set_data([target_x], [target_y])

    return link1, link2, target

animation = FuncAnimation(
    fig,
    update,
    frames=101,
    interval=20,
    blit=True,
    repeat=True
)

plt.show()
