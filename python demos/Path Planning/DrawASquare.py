import numpy as np
import matplotlib.pyplot as plt

# Robot dimensions
L1 = 150
L2 = 150

# Define square drawing
square = [
    (150, 50),
    (190, 50),
    (190, 90),
    (150, 90),
    (150, 50)
]

def generate_line(start, end, points=20):

    x = np.linspace(start[0], end[0], points)
    y = np.linspace(start[1], end[1], points)

    return np.column_stack((x, y))


def generate_path(waypoints):

    path = []

    for i in range(len(waypoints) - 1):

        segment = generate_line(
            waypoints[i],
            waypoints[i + 1]
        )

        # Avoid duplicate points at segment joins
        if i > 0:
            segment = segment[1:]

        path.extend(segment)

    return np.array(path)


# Generate drawing path
path = generate_path(square)

# Visualize drawing
plt.figure(figsize=(7, 7))

plt.plot(
    path[:, 0],
    path[:, 1],
    'b-',
    linewidth=2
)

plt.scatter(
    path[:, 0],
    path[:, 1],
    s=10,
    color='red'
)

plt.title("SCARA Drawing Path")
plt.xlabel("X (mm)")
plt.ylabel("Y (mm)")

plt.axis("equal")
plt.grid(True)
plt.show()