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


def plot_parabola_tuning(shown=(1, 3, 11), save=False):

    # Gains (Kp, Kd, Ki) of the trials shown
    gains = {1: "lin. (1, 0.5, 1), ang. (1, 0.6, 1)",
             3: "lin. (1, 0.5, 1), ang. (0.8, 2, 1)",
             11: "lin. (0.6, 0.5, 1), ang. (0.75, 0.85, 1)"}
    styles = {1: ("tab:orange", "--"), 3: ("tab:red", ":"), 11: ("tab:blue", "-")}

    fig, ax = plt.subplots(figsize=(7, 4.5))

    ref = planner(TRAJECTORY_PLANNER).trajectory_planner("parabola")
    ax.plot([p[0] for p in ref], [p[1] for p in ref], "k-", lw=3, alpha=0.3,
            label="Reference $y=x^2$")

    for k in shown:
        _, pose = FileReader(f"robot_pose_parab_pid_{k}.csv").read_file()
        color, ls = styles.get(k, (None, "-"))
        label = f"Trial {k}" + (" (final)" if k == shown[-1] else "")
        ax.plot([p[0] for p in pose], [p[1] for p in pose], color=color, ls=ls,
                label=f"{label}: {gains.get(k, '')}")

    ax.set_title("Parabola tuning: selected trials")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(True)
    ax.legend(fontsize=8, loc="upper left")
    fig.tight_layout()

    if save:
        fig.savefig("parabola_tuning.png", dpi=300, bbox_inches="tight")

    plt.show()


def plot_error_vs_time(files, save=False, t_start=3.0):
    
    line_styles = ["-", "--", "-.", ":"]
    run_markers = ["o", "s", "^", "v", "D", "P", "x"]

    fig, ax = plt.subplots(figsize=(4, 3.2))
    for idx, filename in enumerate(files):
        _, values = FileReader(filename).read_file()
        first_stamp = values[0][-1]
        t = [(val[-1] - first_stamp) / 1e9 for val in values]
        ax.plot(t, [val[0] for val in values], label=Path(filename).stem,
                ls=line_styles[idx % 4], marker=run_markers[idx % 7],
                markevery=max(1, len(values) // 12), ms=4)

    ax.axhline(0.02, color="k", lw=0.8, ls=":", label="2 cm stop tolerance")
    ax.set_xlim(left=t_start)
    ax.set_ylim(0, 0.6)
    ax.set_title("Linear error vs. time (final approach)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Error (m)")
    ax.grid(True)
    ax.legend(fontsize=7.5)
    fig.tight_layout()

    if save:
        fig.savefig("linear_error_point_all.png", dpi=300, bbox_inches="tight")

    plt.show()


import argparse

if __name__ == "__main__":

    parser = argparse.ArgumentParser(description='Plot controller logs.')
    parser.add_argument('--files', nargs='+',
                        help='CSV files to process')
    parser.add_argument('--compare', action='store_true',
                        help='Overlay two files of the same type')
    parser.add_argument('--save', action='store_true',
                        help='Save plots as PNGs')
    parser.add_argument('--parab-tuning', action='store_true',
                        help='Plot selected parabola tuning trials')
    parser.add_argument('--error-time', action='store_true',
                        help='Linear error vs. time for all given files in one plot')

    args = parser.parse_args()

    if args.parab_tuning:
        plot_parabola_tuning(save=args.save)
    elif not args.files:
        parser.error('--files is required unless --parab-tuning is used')
    elif args.error_time:
        plot_error_vs_time(args.files, save=args.save)
    elif args.compare:
        if len(args.files) != 2:
            parser.error('--compare requires exactly two CSV files')

        plot_errors(args.files[0], args.files[1], args.save)
    else:
        for filename in args.files:
            plot_errors(filename, save=args.save)