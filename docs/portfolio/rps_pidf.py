"""Portfolio figure: flywheel RPS tracking, old gains vs retuned PIDF (commit 7019b523, 2026-11-27).

Real robot data only (docs/portfolio/data):
  old_gains_*.log  TeleOp logcat KMotor goToRps lines, 2026-11-25 (kF 0.01128, kP 0.0493)
  new_pidf_*.log   TeleOp logcat KMotor goToRps lines, 2026-11-28 (kF 0.01828, kP 0.1425)
  shotlogs/*.csv   ShotLogger rows; only event=done is a shot ("marked" rows repeat it with the outcome)

Run: python3 docs/portfolio/rps_pidf.py   -> rps_pidf.png + rps_pidf.svg next to this file
"""
import csv
import re
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).parent
DATA = HERE / "data"
OLD_LOG = DATA / "old_gains_2026-11-25_teleop_goToRps.log"
NEW_LOG = DATA / "new_pidf_2026-11-28_teleop_goToRps.log"

BLUE, ORANGE, GREY = "#257de0", "#f47230", "#8c8c8c"  # dataviz reference palette, validated
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
SETTLE_PCT = 2.0          # FlywheelPIDFTuner "acceptable" band
GATE_RPS = (0.60, 0.75)   # ShooterRun NEAR / MIDDLE+FAR tolerance
ENCODER_STEP = 0.714      # hub velocity resolution, RPS

LINE = re.compile(r"^\S+ (\d\d:\d\d:\d\d\.\d+) .*targetRps=([\d.]+) currentRps=([\d.]+)")


def read_trace(path):
    """-> t (s from first sample), target, current."""
    rows = [LINE.match(l).groups() for l in path.read_text().splitlines() if LINE.match(l)]
    ts = [datetime.strptime(r[0], "%H:%M:%S.%f") for r in rows]
    t = np.array([(x - ts[0]).total_seconds() for x in ts])
    return t, np.array([float(r[1]) for r in rows]), np.array([float(r[2]) for r in rows])


def band_entry(t, err_pct, band):
    """First time |err| is inside band; None if never."""
    inside = np.nonzero(np.abs(err_pct) <= band)[0]
    return t[inside[0]] if len(inside) else None


def read_shots():
    """-> {'nov': errors, 'dec': errors} of CurrentRPS - TargetRPS at release."""
    out = {"nov": [], "dec": []}
    for f in sorted((DATA / "shotlogs").glob("ShotLog_*.csv")):
        key = "nov" if "_2026_11_" in f.name else "dec"
        for r in csv.DictReader(f.open()):
            if r["event"] == "done":
                out[key].append(float(r["CurrentRPS"]) - float(r["TargetRPS"]))
    return {k: np.array(v) for k, v in out.items()}


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def main():
    plt.rcParams.update({"font.family": "sans-serif",
                         "font.sans-serif": ["Helvetica Neue", "Helvetica", "Arial", "DejaVu Sans"],
                         "text.color": INK, "axes.labelcolor": INK})
    fig, (a, b) = plt.subplots(1, 2, figsize=(12, 5.2), gridspec_kw={"width_ratios": [1.15, 1]})
    fig.patch.set_facecolor("white")

    # --- Panel A: tracking error over time ---
    style(a)
    a.axhspan(-SETTLE_PCT, SETTLE_PCT, color=BLUE, alpha=0.07, linewidth=0)
    a.axhline(0, color=INK2, linewidth=0.8)
    a.text(1.78, SETTLE_PCT + 0.15, f"±{SETTLE_PCT:g}% settle band", ha="right", va="bottom", fontsize=8.5, color=INK2)
    # (path, color, legend, annotation xy in data coords)
    for path, color, label, xy in ((OLD_LOG, GREY, "Old gains (kF 0.0113, kP 0.049)", (0.62, 5.2)),
                                   (NEW_LOG, BLUE, "Retuned PIDF (kF 0.0183, kP 0.143)", (0.62, -4.9))):
        t, tgt, cur = read_trace(path)
        err = (cur - tgt) / tgt * 100
        a.step(t, err, where="post", color=color, linewidth=2, label=label)
        te = band_entry(t, err, SETTLE_PCT)
        last = t > t[-1] - 1.0
        a.plot([te], [err[t >= te][0]], "o", ms=7, color=color, mec="white", mew=1.5, zorder=5)
        a.text(*xy, f"{label.split(' (')[0]}: inside ±{SETTLE_PCT:g}% at {te * 1000:.0f} ms,\n"
                    f"then averages {err[last].mean():+.1f}% ({(cur - tgt)[last].mean():+.2f} RPS) over the last 1 s",
               fontsize=8.5, color=INK, va="center")
    a.set_xlim(0, 1.8)
    a.set_ylim(-7, 10)
    a.set_xlabel("Time (s)", fontsize=10)
    a.set_ylabel("Speed error vs target (%)", fontsize=10)
    a.set_title("Holding target speed in TeleOp", loc="left", fontsize=12, fontweight="bold")
    a.legend(loc="upper right", frameon=False, fontsize=9)

    # --- Panel B: error at release, every logged TeleOp shot after the retune ---
    style(b)
    shots = read_shots()
    b.axvspan(-GATE_RPS[1], GATE_RPS[1], color=INK2, alpha=0.08, linewidth=0)
    b.text(0, 0.985, f"ready gate ±{GATE_RPS[0]:.2f}–{GATE_RPS[1]:.2f} RPS", transform=b.get_xaxis_transform(),
           ha="center", va="top", fontsize=8.5, color=INK2,
           bbox=dict(facecolor="white", edgecolor="none", pad=1.5), zorder=6)
    bins = np.arange(-3, 3.01, 0.25)
    for key, color, span in (("nov", BLUE, "Nov 27–29"), ("dec", ORANGE, "Dec 3–6")):
        e = shots[key]
        w = np.full(len(e), 100 / len(e))  # % of shots, so unequal n compare fairly
        b.hist(e, bins=bins, weights=w, histtype="stepfilled", color=color, alpha=0.18)
        b.hist(e, bins=bins, weights=w, histtype="step", color=color, linewidth=2,
               label=f"{span} (n={len(e)})\nmean {e.mean():+.2f}, σ {e.std():.2f} RPS")
        b.axvline(np.median(e), color=color, linewidth=1.2, linestyle="--")
    b.set_xlim(-3, 3)
    b.set_ylim(0, 40)
    b.set_xlabel("Shooter RPS − target at ball release", fontsize=10)
    b.set_ylabel("Share of shots (%)", fontsize=10)
    b.set_title("Speed error on every logged shot", loc="left", fontsize=12, fontweight="bold")
    b.legend(loc="upper left", frameon=False, fontsize=9, labelspacing=1.0)

    fig.suptitle("Flywheel velocity control after the PIDF retune", x=0.06, ha="left",
                 fontsize=15, fontweight="bold")
    fig.text(0.06, 0.015,
             f"Robot logs. Left: two separate TeleOp captures (Nov 25 old gains coming down from overshoot; "
             f"Nov 28 new PIDF recovering after a shot), aligned at first sample. Encoder reads in {ENCODER_STEP} RPS steps.\n"
             "Right: shots only feed once the flywheel is inside the ready gate, so the spread is bounded by the gate. "
             "Dashed lines = medians.",
             fontsize=8, color=INK2, va="bottom")
    fig.tight_layout(rect=(0, 0.07, 1, 0.97))
    for ext in ("png", "svg"):
        fig.savefig(HERE / f"rps_pidf.{ext}", dpi=300, facecolor="white")


if __name__ == "__main__":
    t_old, _, _ = read_trace(OLD_LOG)
    t_new, _, _ = read_trace(NEW_LOG)
    s = read_shots()
    assert (len(t_old), len(t_new)) == (94, 65), (len(t_old), len(t_new))
    assert len(s["nov"]) + len(s["dec"]) == 530 and len(s["dec"]) > 0, {k: len(v) for k, v in s.items()}
    assert band_entry(np.array([0, 1, 2.]), np.array([5, 1, 3.]), 2) == 1
    assert band_entry(np.array([0, 1.]), np.array([5, 5.]), 2) is None
    main()
    print("wrote", HERE / "rps_pidf.png", {k: len(v) for k, v in s.items()})
