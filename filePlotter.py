
# Plot logged sensor data

import matplotlib.pyplot as plt
import math
import argparse


def read_sensor_file(filename):
    """
    Read existing CSV files, including laser ranges
    containing square brackets.
    """

    headers = []
    values = []

    with open(filename, 'r') as file:

        # Read headers
        headers = [
            h.strip()
            for h in file.readline().split(',')
            if h.strip()
        ]

        # Read sensor data
        for line in file:

            row = []

            for val in line.strip().split(','):

                # Remove spaces, quotes and list brackets
                val = val.strip().strip('"').strip("'")
                val = val.replace('[', '').replace(']', '')
                val = val.strip()

                if val == '':
                    continue

                row.append(float(val))

            if row:
                values.append(row)

    return headers, values


def plot_errors(filename):

    headers, values = read_sensor_file(filename)

    if not values:
        print("No data found in", filename)
        return

    first_stamp = values[0][-1]

    time_list = []

    for val in values:
        time_list.append((val[-1] - first_stamp) / 1e9)

    plt.figure()

    for i in range(len(headers) - 1):

        plt.plot(
            time_list,
            [row[i] for row in values],
            label=headers[i]
        )

    plt.xlabel("Time (seconds)")
    plt.ylabel("Sensor Values")
    plt.title(filename)
    plt.legend()
    plt.grid()
    plt.show()


def plot_laser(filename):

    headers, values = read_sensor_file(filename)

    if not values:
        print("No laser data found")
        return

    # Only use the first laser scan
    scan = values[0]

    # All elements except last two are laser ranges
    ranges = scan[:-2]

    # Second last element is angle_increment
    angle_increment = scan[-2]

    x_points = []
    y_points = []

    for i in range(len(ranges)):

        r = ranges[i]

        # Ignore inf and NaN values
        if not math.isfinite(r):
            continue

        # Angle of current laser reading
        angle = i * angle_increment

        # Polar to Cartesian conversion
        x = r * math.cos(angle)
        y = r * math.sin(angle)

        x_points.append(x)
        y_points.append(y)

    plt.figure()

    plt.scatter(
        x_points,
        y_points,
        s=5,
        label="LiDAR Points"
    )

    # Robot at origin
    plt.scatter(
        0,
        0,
        color="red",
        label="Robot"
    )

    plt.xlabel("X (m)")
    plt.ylabel("Y (m)")
    plt.title("LiDAR Scan (Cartesian Coordinates)")

    plt.axis("equal")
    plt.grid()
    plt.legend()
    plt.show()


if __name__ == "__main__":

    parser = argparse.ArgumentParser(
        description="Plot logged sensor data"
    )

    parser.add_argument(
        '--files',
        nargs='+',
        required=True,
        help='List of CSV files to plot'
    )

    args = parser.parse_args()

    print("Plotting files:", args.files)

    for filename in args.files:

        if "laser" in filename.lower():
            plot_laser(filename)
        else:
            plot_errors(filename)
