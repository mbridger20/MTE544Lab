import numpy as np
import matplotlib.pyplot as plt
import time

from math import sqrt
from a_star import search


def calculate_path_length(path):

    if not path:
        return float("inf")

    length = 0

    for i in range(1, len(path)):

        dx = path[i][0] - path[i-1][0]
        dy = path[i][1] - path[i-1][1]

        length += sqrt(dx**2 + dy**2)

    return length


if __name__ == "__main__":

    # Create test maze
    maze = np.zeros((12, 16))

    # Add obstacle
    maze[0:9, 7] = 1

    # Define start and goal
    start = (2, 2)
    end = (13, 2)

    # Test Euclidean heuristic
    start_time = time.perf_counter()

    euclidean_path = search(
        maze, start, end, heuristic="euclidean"
    )

    euclidean_time = time.perf_counter() - start_time

    # Test Manhattan heuristic
    start_time = time.perf_counter()

    manhattan_path = search(
        maze, start, end, heuristic="manhattan"
    )

    manhattan_time = time.perf_counter() - start_time

    # Calculate path lengths
    euclidean_length = calculate_path_length(euclidean_path)
    manhattan_length = calculate_path_length(manhattan_path)

    # Print results
    print("\nEUCLIDEAN RESULTS")
    print("Path:", euclidean_path)
    print("Length:", euclidean_length)
    print("Time:", euclidean_time, "seconds")

    print("\nMANHATTAN RESULTS")
    print("Path:", manhattan_path)
    print("Length:", manhattan_length)
    print("Time:", manhattan_time, "seconds")

    # Check that both paths reach the goal
    assert euclidean_path, "Euclidean path not found"
    assert manhattan_path, "Manhattan path not found"

    assert euclidean_path[0] == start
    assert manhattan_path[0] == start

    assert euclidean_path[-1] == end
    assert manhattan_path[-1] == end

    # Plot original maze
    plt.imshow(maze, cmap="gray_r", origin="upper")

    # Plot Euclidean path
    if euclidean_path:
        x, y = zip(*euclidean_path)
        plt.plot(x, y, "b-", label="Euclidean", linewidth=3)

    # Plot Manhattan path
    if manhattan_path:
        x, y = zip(*manhattan_path)
        plt.plot(x, y, "r--", label="Manhattan", linewidth=2)

    # Plot start and goal
    plt.scatter(*start, color="green", label="Start")
    plt.scatter(*end, color="orange", label="Goal")

    plt.title("A* Heuristic Comparison")
    plt.xlabel("X coordinate (pixels)")
    plt.ylabel("Y coordinate (pixels)")
    plt.legend()
    plt.grid()
    plt.show()