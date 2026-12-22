
import numpy as np
import matplotlib.pyplot as plt

# Robot link lengths
L1 = 2
L2 = 2

# Target position
x = 3
y = 1

# Step 1: Calculate D
D = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)

# Step 2: THIS IS THE IMPORTANT PART
# Only difference is the minus sign!

theta2_up = -np.arccos(D)
theta2_down = np.arccos(D)

# Step 3: Calculate theta1 for each solution
def get_theta1(theta2):
    return (
        np.arctan2(y, x)
        - np.arctan2(
            L2 * np.sin(theta2),
            L1 + L2 * np.cos(theta2)
        )
    )

theta1_up = get_theta1(theta2_up)
theta1_down = get_theta1(theta2_down)


# Step 4: Draw the robot
def draw_robot(ax, theta1, theta2, title, color):

    # Base
    base = (0, 0)

    # Elbow position
    elbow_x = L1 * np.cos(theta1)
    elbow_y = L1 * np.sin(theta1)

    # End effector position
    end_x = elbow_x + L2 * np.cos(theta1 + theta2)
    end_y = elbow_y + L2 * np.sin(theta1 + theta2)

    # Draw links
    ax.plot(
        [0, elbow_x, end_x],
        [0, elbow_y, end_y],
        "o-",
        linewidth=5,
        markersize=10,
        color=color
    )

    # Draw target
    ax.plot(x, y, "r*", markersize=20)

    ax.set_xlim(-1, 5)
    ax.set_ylim(-1, 5)
    ax.set_aspect("equal")
    ax.grid()
    ax.set_title(title, fontsize=14)


# Step 5: Show both solutions
fig, axes = plt.subplots(1, 2, figsize=(11, 5))

draw_robot(
    axes[0],
    theta1_up,
    theta2_up,
    "ELBOW UP (+)",
    "blue"
)

draw_robot(
    axes[1],
    theta1_down,
    theta2_down,
    "ELBOW DOWN (-)",
    "orange"
)

plt.show()

# Print the angles
print("ELBOW UP")
print("Theta 1:", np.degrees(theta1_up))
print("Theta 2:", np.degrees(theta2_up))

print("\nELBOW DOWN")
print("Theta 1:", np.degrees(theta1_down))
print("Theta 2:", np.degrees(theta2_down))
