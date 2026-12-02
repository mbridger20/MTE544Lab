# Plots for the lab 4 report
# run from the lab folder: python3 plot_paths.py
# makes images/paths_goals.png
 
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
 
MAP = "sim_house"
RES = 0.05          # from sim_house.yaml
ORIGIN = (-7.31, -3.4)
XLIM = (-5.4, 2.0)
YLIM = (-1.4, 4.3)
GOALS = [("A", "-1.8", "0.5"), ("B", "-3.4", "3.6")]
 
plt.rcParams.update({"font.size": 8, "axes.titlesize": 9, "legend.fontsize": 6.5})
os.makedirs("images", exist_ok=True)
 
img = plt.imread(MAP + ".pgm").astype(float)
if img.max() <= 1:
    img = img * 255
H, W = img.shape
ox, oy = ORIGIN
extent = [ox, ox + W * RES, oy, oy + H * RES]
 
 
def load(name):
    return np.loadtxt(name, delimiter=",", skiprows=1)
 
 
# planned vs actual paths
fig, axs = plt.subplots(1, 2, figsize=(7.2, 3.05))
colors = {"manhattan": ("tab:red", "darkred"), "euclidean": ("tab:blue", "navy")}
 
for ax, (label, gx, gy) in zip(axs, GOALS):
    ax.imshow(img, cmap="gray", extent=extent, origin="upper", vmin=0, vmax=255)
 
    for h in ["manhattan", "euclidean"]:
        plan = load(f"path_{h}_{gx}_{gy}.csv")
        actual = load(f"actual_{h}_{gx}_{gy}.csv")
        ax.plot(plan[:, 0], plan[:, 1], lw=3.2, alpha=0.45, color=colors[h][0], label=h.capitalize() + " planned")
        ax.plot(actual[:, 0], actual[:, 1], "--", lw=1.1, color=colors[h][1], label=h.capitalize() + " actual")
 
        # numbers for the table
        dist = np.sqrt(((actual[:, None, :] - plan[None, :, :]) ** 2).sum(axis=2)).min(axis=1)
        length = np.sum(np.linalg.norm(np.diff(actual, axis=0), axis=1))
        final_err = np.linalg.norm(actual[-1] - plan[-1])
        print(f"goal {label} {h}: length {length:.2f} m, time {len(actual) / 10:.1f} s, "
              f"mean dev {dist.mean():.3f} m, max dev {dist.max():.3f} m, final err {final_err:.3f} m")
 
    start = plan[0]
    ax.plot(start[0], start[1], "o", color="limegreen", mec="k", ms=7, label=f"Start ({start[0]:.1f}, {start[1]:.1f})", zorder=5)
    ax.plot(float(gx), float(gy), "*", color="gold", mec="k", ms=12, label=f"Goal {label} ({gx}, {gy})", zorder=5)
    ax.set_xlim(XLIM)
    ax.set_ylim(YLIM)
    ax.set_aspect("equal")
    ax.set_title(f"Goal {label}: planned vs. executed paths")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True, alpha=0.5)
    ax.legend(loc="upper right", framealpha=0.9)
 
fig.tight_layout()
fig.savefig("images/paths_goals.png", dpi=250, bbox_inches="tight")
 