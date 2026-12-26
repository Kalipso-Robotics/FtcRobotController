"""Does the drive feedforward predict drives it was not fitted on?

Fits kS, kV, kA on runs 1-8 of a DriveSysIdTunerRaw CSV, then predicts how far the robot goes in every later run from
the logged motor power alone. Compares odometry fit windows, and the constants in PurePursuitConfig on 2026-12-25.
Usage: python3 drive_sysid_check.py robot-logs/pull-20261224-2020/DriveSysIdTunerRaw_2026_12_24__19_40_31_808.csv [out.png]
"""
import csv
import sys
from collections import defaultdict

import numpy as np

LIVE = np.array([0.2022, 0.0003283, 0.00003197])


def load(path):
    runs, names = defaultdict(list), {}
    with open(path) as f:
        for r in csv.reader(f):
            try:
                runs[int(r[0])].append([float(x) for x in r[2:5]])  # t, distance, power
                names[int(r[0])] = r[1]
            except (ValueError, IndexError):
                pass
    out = {}
    for k, v in runs.items():
        d = np.array(v)
        d = d[np.r_[True, np.diff(d[:, 0]) > 0]]
        if len(d) > 40:
            out[k] = d
    return out, names


def points(d, half_window):
    """(power, velocity, acceleration) from a quadratic through the odometry, the same way as FeedforwardFit.java."""
    t, x, p = d.T
    out = []
    for i in range(len(t)):
        m = np.abs(t - t[i]) <= half_window
        if t[i] - t[0] < half_window or t[-1] - t[i] < half_window or m.sum() < 5:
            continue
        c = np.polyfit(t[m] - t[i], x[m] - x[i], 2)
        if abs(c[1]) > 100 and p[i] * c[1] > 0:
            out.append((p[i], c[1], 2 * c[0]))
    return np.array(out)


def fit(runs, ids, half_window):
    d = np.vstack([points(runs[i], half_window) for i in ids])
    x = np.c_[np.sign(d[:, 1]), d[:, 1], d[:, 2]]
    return np.linalg.lstsq(x, d[:, 0], rcond=None)[0]


def predict(k, d):
    """Distance and velocity from motor power only."""
    t, _, p = d.T
    v = x = 0.0
    xs, vs = [0.0], [0.0]
    for i in range(1, len(t)):
        n = max(1, int((t[i] - t[i - 1]) / 0.002))
        h = (t[i] - t[i - 1]) / n
        for j in range(n):
            power = np.interp(t[i - 1] + (j + 0.5) * h, t, p)
            friction = k[0] * np.sign(v) if abs(v) > 1 else np.clip(power, -k[0], k[0])
            v += h * (power - friction - k[1] * v) / k[2]
            x += h * v
        xs.append(x)
        vs.append(v)
    return np.array(xs), np.array(vs)


def score(k, runs, ids):
    return np.sqrt(np.mean([np.mean((predict(k, runs[i])[0] - runs[i][:, 1]) ** 2) for i in ids]))


def main():
    runs, names = load(sys.argv[1])
    train, test = [i for i in runs if i <= 8], [i for i in runs if i > 8]
    if not train or not test:
        sys.exit("needs runs up to 8 to fit and later runs to predict")
    print("constants in the code     distance error on runs %d-%d: %.0f mm" % (test[0], test[-1], score(LIVE, runs, test)))
    for w in (0.05, 0.075, 0.1, 0.125, 0.15, 0.2):
        k = fit(runs, train, w)
        print("window +-%3.0f ms  kS %.3f  kV %.6f  kA %.6f   %.0f mm" % (w * 1000, *k, score(k, runs, test)))
    if len(sys.argv) > 2:
        plot(runs, names, test, fit(runs, train, 0.15), sys.argv[2])


def plot(runs, names, test, k, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    slow = next(i for i in test if names[i] == "Slow ramp forward")
    fast = next(i for i in test if names[i] == "Fast ramp forward")
    plt.rcParams.update({"font.family": "Helvetica Neue", "font.size": 11})
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.4), sharey=True)
    for ax, i in zip(axes, (slow, fast)):
        d = runs[i]
        t = d[:, 0]
        ax.plot(t, d[:, 1], color="#222222", lw=5, alpha=0.25, solid_capstyle="round")
        ax.plot(t, predict(LIVE, d)[0], color="#f47230", lw=2, ls=(0, (5, 3)))
        ax.plot(t, predict(k, d)[0], color="#257de0", lw=2)
        ax.set_title("%s, run %d" % (names[i], i), loc="left", fontsize=11)
        ax.set_xlabel("time (s)")
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", color="#e6e6e6")
    axes[0].set_ylabel("distance driven (mm)")
    fig.legend(axes[0].lines, ["measured by odometry", "predicted, constants in the code (50 ms window)", "predicted, refit (150 ms window)"],
                   frameon=False, loc="lower left", ncol=3)
    fig.suptitle("Predicting drives the fit never saw, from motor power alone", x=0.01, ha="left", fontsize=14, fontweight="bold")
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(path, dpi=170)


if __name__ == "__main__":
    main()
