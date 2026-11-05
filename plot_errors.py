
import matplotlib.pyplot as plt
from pathlib import Path
from utilities import FileReader
from planner import planner, TRAJECTORY_PLANNER


def plot_errors(filename, compare_file=None, save=False):

    files = [filename] + ([compare_file] if compare_file else [])
    is_pose = "pose" in filename
    is_angular = "angular" in filename
    unit = "rad" if is_angular else "m"

    fig, axes = plt.subplots(1, 2 if is_pose else 3, figsize=(14, 5))

    for filename in files:
        headers, values = FileReader(filename).read_file()

        first_stamp = values[0][-1]
        time_list = [(val[-1] - first_stamp) / 1e9 for val in values]

        name = Path(filename).stem

        # State space: x-y for pose, e-e_dot for errors
        axes[0].plot(
            [val[0] for val in values],
            [val[1] for val in values],
            label=name
        )

        if is_pose:
            # Plot the correct reference trajectory
            if filename == files[0]:
                if "parab" in name or "sig" in name:
                    shape = "parabola" if "parab" in name else "sigmoid"
                    ref = planner(TRAJECTORY_PLANNER).trajectory_planner(shape)

                    axes[0].plot(
                        [p[0] for p in ref],
                        [p[1] for p in ref],
                        "k--", label="Reference"
                    )
                else:
                    axes[0].plot(1.0, 1.0, "kx", label="Target (1, 1)")

            # Plot x, y, theta versus time
            for i in range(len(headers) - 1):
                axes[1].plot(
                    time_list,
                    [val[i] for val in values],
                    label=f"{name}: {headers[i]}"
                )

        else:
            # Plot error and error derivative versus time
            axes[1].plot(
                time_list, [val[0] for val in values], label=name
            )
            axes[2].plot(
                time_list, [val[1] for val in values], label=name
            )

    # Titles and axis labels
    axes[0].set_title("Robot path" if is_pose else "Error vs. error derivative")
    axes[0].set_xlabel("x (m)" if is_pose else f"Error ({unit})")
    axes[0].set_ylabel("y (m)" if is_pose else f"Error derivative ({unit}/s)")

    axes[1].set_title("Robot states" if is_pose else "Error vs. time")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("State (m or rad)" if is_pose else f"Error ({unit})")

    if not is_pose:
        axes[2].set_title("Error derivative vs. time")
        axes[2].set_xlabel("Time (s)")
        axes[2].set_ylabel(f"Error derivative ({unit}/s)")

    for ax in axes:
        ax.grid(True)
        ax.legend(fontsize=8)

    fig.tight_layout()

    # Optionally save for Overleaf
    if save:
        filename_stem = Path(files[0]).stem

        if compare_file:
            filename_stem += "_vs_" + Path(compare_file).stem

        fig.savefig(filename_stem + ".png", dpi=300, bbox_inches="tight")

    plt.show()


import argparse

if __name__ == "__main__":

    parser = argparse.ArgumentParser(description='Plot controller logs.')
    parser.add_argument('--files', nargs='+', required=True,
                        help='CSV files to process')
    parser.add_argument('--compare', action='store_true',
                        help='Overlay two files of the same type')
    parser.add_argument('--save', action='store_true',
                        help='Save plots as PNGs')

    args = parser.parse_args()

    if args.compare:
        if len(args.files) != 2:
            parser.error('--compare requires exactly two CSV files')

        plot_errors(args.files[0], args.files[1], args.save)
    else:
        for filename in args.files:
            plot_errors(filename, save=args.save)
