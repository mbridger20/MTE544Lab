import sys
import math

target = (1.0, 1.0)
tol = 0.02   # 2cm, same as stop condition in decisions.py


def read_pose(filename):
    rows = []
    with open(filename) as f:
        next(f)  # skip header
        for line in f:
            vals = [v.strip() for v in line.split(",") if v.strip() != ""]
            if len(vals) >= 4:
                rows.append([float(v) for v in vals[:4]])  # x y theta stamp
    return rows


def get_metrics(filename):
    rows = read_pose(filename)


    x0, y0, _, t0 = rows[0]
    dist = math.hypot(target[0] - x0, target[1] - y0)
    
    # unit vector pointing at the target
    
    ux, uy = (target[0] - x0) / dist, (target[1] - y0) / dist

    times = [(r[3] - t0) / 1e9 for r in rows]   # ns -> s
    # how far along the start->target line we are (0 = start, 1 = at target)
    prog = [((r[0] - x0) * ux + (r[1] - y0) * uy) / dist for r in rows]
    err = [math.hypot(target[0] - r[0], target[1] - r[1]) for r in rows]

    def time_at(frac):
        # first time we pass frac, interpolate between the 2 samples so it's not stuck to the 10Hz grid
        for i in range(1, len(prog)):
            if prog[i] >= frac:
                p0, p1 = prog[i - 1], prog[i]
                return times[i - 1] + (frac - p0) / (p1 - p0) * (times[i] - times[i - 1])
        return None

    t10 = time_at(0.1)
    t90 = time_at(0.9) # to find rise time we need the time to get to 90%
    rise = t90 - t10 if (t10 is not None and t90 is not None) else None

    # settling: find last sample thats still outside 2cm, settled = the one after it
    last_out = -1
    for i, e in enumerate(err):
        if e > tol:
            last_out = i
    settle = times[last_out + 1] if last_out < len(err) - 1 else None   # None = never settled

    # overshoot get the max value past the setpoint and return
    overshoot = max(0.0, max(prog) - 1.0) * 100
    return rise, settle, err[-1], overshoot


if __name__ == "__main__":
    def fmt(x, n):
        return "--" if x is None else f"{x:.{n}f}"

    #print it nice
    print(f"{'file':32s} {'rise(s)':>8s} {'settle(s)':>10s} {'final(m)':>9s} {'over(%)':>8s}")
    for fname in sys.argv[1:]:
        rise, settle, final_err, over = get_metrics(fname)
        print(f"{fname:32s} {fmt(rise, 2):>8s} {fmt(settle, 2):>10s} {fmt(final_err, 4):>9s} {fmt(over, 2):>8s}")