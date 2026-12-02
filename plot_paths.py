"""Plot the planned A* paths over the map, one figure per goal.

Run from the folder that has room.pgm, room.yaml and the path_*.csv files:
    python3 plot_paths.py            # uses room
    python3 plot_paths.py --map sim_house
If actual_<heuristic>_<gx>_<gy>.csv files (the robot's real path from
decisions.py) are present, they are drawn as dashed lines on top of the plan.
Needs only matplotlib and numpy (no ROS).
"""
import argparse, csv, glob, re, os
import numpy as np
import matplotlib.pyplot as plt

COLORS = {"manhattan": "tab:red", "euclidean": "tab:blue"}


def read_yaml(path):
    txt = open(path).read()
    res = float(re.search(r"resolution:\s*([-\d.eE]+)", txt).group(1))
    ox, oy = [float(v) for v in re.search(r"origin:\s*\[([^\]]+)\]", txt).group(1).split(",")[:2]]
    return res, ox, oy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="room")
    a = ap.parse_args()

    img = plt.imread(a.map + ".pgm")
    res, ox, oy = read_yaml(a.map + ".yaml")
    h, w = img.shape[:2]
    extent = [ox, ox + w * res, oy, oy + h * res]

    goals = {}
    for f in sorted(glob.glob("path_*_*_*.csv")):
        _, heur, gx, gy = os.path.splitext(f)[0].split("_")
        goals.setdefault((gx, gy), {})[heur] = f

    if not goals:
        print("no path_<heuristic>_<gx>_<gy>.csv files found here")
        return

    for n, ((gx, gy), runs) in enumerate(goals.items(), 1):
        fig, ax = plt.subplots(figsize=(7, 7))
        ax.imshow(img, cmap="gray", extent=extent, origin="upper")
        for heur, f in runs.items():
            pts = np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)
            ax.plot(pts[:, 0], pts[:, 1], "-", lw=2, color=COLORS.get(heur), label=f"{heur} planned ({len(pts)} points)")
            act = f"actual_{heur}_{gx}_{gy}.csv"
            if os.path.exists(act):
                a = np.loadtxt(act, delimiter=",", skiprows=1, ndmin=2)
                ax.plot(a[:, 0], a[:, 1], "--", lw=1.5, color=COLORS.get(heur), alpha=0.8, label=f"{heur} actual (robot)")
                # distance from each actual point to the closest planned point
                d = np.sqrt(((a[:, None, :2] - pts[None, :, :2]) ** 2).sum(axis=2)).min(axis=1)
                print(f"goal ({gx},{gy}) {heur}: mean deviation {d.mean():.3f} m, max {d.max():.3f} m")
        first = np.loadtxt(next(iter(runs.values())), delimiter=",", skiprows=1, ndmin=2)
        ax.plot(first[0, 0], first[0, 1], "go", ms=10, label="start")
        ax.plot(first[-1, 0], first[-1, 1], "r*", ms=15, label="goal")
        ax.set_title(f"A* path to goal ({gx}, {gy}) m")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.grid(True)
        ax.legend()
        out = f"goal{n}_paths.png"
        fig.savefig(out, dpi=200, bbox_inches="tight")
        print("saved", out)

    if os.path.exists("astar_stats.csv"):
        print("\nastar_stats.csv:")
        print(open("astar_stats.csv").read())


if __name__ == "__main__":
    main()
