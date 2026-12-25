
import numpy as np
import matplotlib.pyplot as plt


# ==========================================
# 1. ROBOT PARAMETERS
# ==========================================

L1 = 2.0
L2 = 1.5

target_x = 2.0
target_y = 1.0


# ==========================================
# 2. FORWARD KINEMATICS
# ==========================================

def forward_kinematics(L1, L2, theta1, theta2):
    """
    Calculate end-effector position.

    Angles are in radians.
    theta2 is relative to link 1.
    """

    x = (
        L1 * np.cos(theta1)
        + L2 * np.cos(theta1 + theta2)
    )

    y = (
        L1 * np.sin(theta1)
        + L2 * np.sin(theta1 + theta2)
    )

    return x, y


# ==========================================
# 3. INVERSE KINEMATICS
# ==========================================

def inverse_kinematics(L1, L2, x, y):
    """
    Calculate both possible IK solutions.

    Returns:
        List of (theta1, theta2) pairs.
        None if target is unreachable.
    """

    D = (
        x**2 + y**2 - L1**2 - L2**2
    ) / (2 * L1 * L2)

    # Check reachability
    if D < -1 or D > 1:
        return None

    # Protect against numerical errors
    D = np.clip(D, -1.0, 1.0)

    # Two possible configurations
    theta2_positive = np.arccos(D)
    theta2_negative = -np.arccos(D)

    solutions = []

    for theta2 in [
        theta2_positive,
        theta2_negative
    ]:

        theta1 = (
            np.arctan2(y, x)
            - np.arctan2(
                L2 * np.sin(theta2),
                L1 + L2 * np.cos(theta2)
            )
        )

        solutions.append((theta1, theta2))

    return solutions


# ==========================================
# 4. ROBOT VISUALIZATION
# ==========================================

def plot_robot(
    L1, L2, theta1, theta2,
    ax, color, label
):

    # Base
    x0, y0 = 0, 0

    # Elbow position
    xe = L1 * np.cos(theta1)
    ye = L1 * np.sin(theta1)

    # End-effector position
    x, y = forward_kinematics(
        L1, L2, theta1, theta2
    )

    # Draw robot links
    ax.plot(
        [x0, xe, x],
        [y0, ye, y],
        "o-",
        linewidth=4,
        markersize=8,
        color=color,
        label=label
    )

    # Mark joints
    ax.plot(
        x0, y0,
        "ko",
        markersize=10,
        label="Base"
    )

    ax.plot(
        xe, ye,
        "go",
        markersize=10,
        label="Elbow"
    )

    ax.plot(
        x, y,
        "ro",
        markersize=10,
        label="End effector"
    )


# ==========================================
# 5. REACHABILITY CHECK
# ==========================================

def check_reachability(L1, L2, x, y):

    r = np.sqrt(x**2 + y**2)

    min_reach = abs(L1 - L2)
    max_reach = L1 + L2

    return min_reach <= r <= max_reach


# ==========================================
# 6. SOLVE INVERSE KINEMATICS
# ==========================================

print("\n========== 2-DOF ROBOT ==========")

print("Link 1:", L1)
print("Link 2:", L2)

print("Target:", (target_x, target_y))

if not check_reachability(
    L1, L2, target_x, target_y
):

    print("\nTarget is unreachable!")

else:

    solutions = inverse_kinematics(
        L1, L2, target_x, target_y
    )

    print("\nTarget is reachable!")

    # ======================================
    # 7. DISPLAY BOTH SOLUTIONS
    # ======================================

    for i, (theta1, theta2) in enumerate(
        solutions
    ):

        print(f"\nSolution {i+1}")

        print(
            "Theta 1:",
            np.degrees(theta1),
            "degrees"
        )

        print(
            "Theta 2:",
            np.degrees(theta2),
            "degrees"
        )

        # Verify using forward kinematics
        x_check, y_check = forward_kinematics(
            L1, L2, theta1, theta2
        )

        error = np.sqrt(
            (x_check - target_x)**2
            + (y_check - target_y)**2
        )

        print("Calculated position:", x_check, y_check)
        print("Position error:", error)

    # ======================================
    # 8. VISUALIZE BOTH CONFIGURATIONS
    # ======================================

    fig, axes = plt.subplots(
        1, 2,
        figsize=(12, 6)
    )

    colors = ["royalblue", "darkorange"]

    for i, (theta1, theta2) in enumerate(
        solutions
    ):

        ax = axes[i]

        plot_robot(
            L1, L2,
            theta1, theta2,
            ax,
            colors[i],
            f"Solution {i+1}"
        )

        # Plot target
        ax.plot(
            target_x,
            target_y,
            "r*",
            markersize=18,
            label="Target"
        )

        # Workspace limits
        limit = L1 + L2 + 0.5

        ax.set_xlim(-limit, limit)
        ax.set_ylim(-limit, limit)

        ax.set_aspect("equal")
        ax.grid(True)

        ax.set_xlabel("X position")
        ax.set_ylabel("Y position")

        ax.set_title(
            f"Solution {i+1}\n"
            f"theta1 = {np.degrees(theta1):.2f}°\n"
            f"theta2 = {np.degrees(theta2):.2f}°"
        )

        ax.legend()

    plt.suptitle(
        "2-DOF Robot: Elbow Configurations",
        fontsize=15
    )

    plt.tight_layout()
    plt.show()


# ==========================================
# 9. PRACTICE TARGETS
# ==========================================

practice_targets = [
    (2.0, 1.0),
    (1.0, 2.0),
    (3.5, 0.0),
    (4.0, 0.0),
    (0.5, 0.0)
]

print("\n========== PRACTICE ==========")

for x, y in practice_targets:

    solutions = inverse_kinematics(
        L1, L2, x, y
    )

    print(f"\nTarget: ({x}, {y})")

    if solutions is None:

        print("Unreachable")

    else:

        print(
            "Number of IK solutions:",
            len(solutions)
        )

        for i, (t1, t2) in enumerate(solutions):

            print(
                f"Solution {i+1}: "
                f"theta1={np.degrees(t1):.2f}°, "
                f"theta2={np.degrees(t2):.2f}°"
            )
