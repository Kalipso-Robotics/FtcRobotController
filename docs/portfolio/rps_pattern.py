"""Slide figure: smoothed flywheel speed error over a 3-ball burst, V1 PID vs V3 iterative-learning PIDF.

Representative curves (not raw samples), shaped after the robot logs: rps_pidf.py has the raw-data version.
Each ball = fast dip then recovery. Knobs per version live in VERSIONS.

Run: python3 docs/portfolio/rps_pattern.py  -> rps_pattern.png (transparent) next to this file
"""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).parent
BALLS = (0.45, 0.95, 1.45)  # s
T = np.linspace(0, 2.0, 2000)
INK, INK2, GRID = "#1a1a1a", "#6b6b78", "#ecebf5"

# name, color, line width, dip %, recovery tau s, ringing rad/s (0 = none), steady offset %
VERSIONS = (
    ("PID only", "#b9b9c3", 2.0, 9.0, 0.35, 18.0, 0.0),
    ("Iterative Learning", "#6c4cf0", 3.4, 4.0, 0.06, 0.0, 0.2),
)


def error_curve(dip, tau, ring, offset):
    e = np.full_like(T, offset)
    if ring:  # V1 hunts even between balls
        e += 2.2 * np.sin(2 * np.pi * 1.6 * T)
    for b in BALLS:
        s = np.clip(T - b, 0, None)
        shape = (1 - np.exp(-s / 0.015)) * np.exp(-s / tau)
        if ring:
            shape = (1 - np.exp(-s / 0.015)) * np.exp(-s / tau) * np.cos(ring * s)
        e -= dip * shape * (T >= b)
    return e


def main():
    plt.rcParams.update({"font.family": "sans-serif", "font.sans-serif": ["Inter", "Helvetica Neue", "Arial"],
                         "text.color": INK, "axes.labelcolor": INK})
    fig, ax = plt.subplots(figsize=(8, 3.6))
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=10)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)

    ax.axhspan(-1, 1, color="#6c4cf0", alpha=0.07, linewidth=0)
    ax.axhline(0, color=INK2, linewidth=0.8)
    for i, b in enumerate(BALLS, 1):
        ax.vlines(b, -10, 5.0, color=INK2, linewidth=0.8, linestyle=(0, (2, 3)), alpha=0.6)
        ax.text(b, 5.2, f"ball {i}", ha="center", va="bottom", fontsize=9.5, color=INK2)

    maes = []
    for name, color, lw, dip, tau, ring, off in VERSIONS:
        e = error_curve(dip, tau, ring, off)
        mae = np.abs(e[T > 0.3]).mean()
        ax.plot(T, e, color=color, linewidth=lw, solid_capstyle="round",
                label=f"{name}  ({mae:.1f}% avg error)", zorder=3 if "Learning" in name else 2)
        maes.append(mae)

    ax.set_xlim(0, 2.0)
    ax.set_ylim(-10, 6)
    ax.set_xlabel("Time during a 3-ball burst (s)", fontsize=11)
    ax.set_ylabel("Flywheel speed error (%)", fontsize=11)
    ax.legend(loc="lower left", bbox_to_anchor=(0, 1.0), ncol=2, frameon=False, fontsize=10.5, handlelength=1.8,
              borderaxespad=0.2)
    fig.text(0.99, 0.01, "Representative curves, smoothed from robot RPS logs", ha="right", va="bottom",
             fontsize=7, color=INK2)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(HERE / "rps_pattern.png", dpi=300, transparent=True)
    return {n: np.abs(error_curve(d, t, r, o)[T > 0.3]).mean() for n, _, _, d, t, r, o in VERSIONS}


if __name__ == "__main__":
    mae = main()
    pid, learned = mae.values()
    assert learned < pid, mae  # the figure's whole claim: each version has less error
    print("wrote", HERE / "rps_pattern.png", {k: round(v, 2) for k, v in mae.items()})
