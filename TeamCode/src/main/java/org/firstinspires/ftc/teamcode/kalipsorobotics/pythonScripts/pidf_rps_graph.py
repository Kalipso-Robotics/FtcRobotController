"""Graph PIDFDataGraph CSVs: flywheel RPS with PIDF OFF (open loop) vs ON.

usage: python3 pidf_rps_graph.py PIDFDataGraph_*.csv   -> saves <first csv>.png next to it
"""
import sys

import matplotlib.pyplot as plt
import pandas as pd

COLORS = {"OFF": "#d1495b", "ON": "#2e86ab"}
LABELS = {"OFF": "Before PIDF (open loop)", "ON": "After PIDF"}


def summarize(df):
    """Per mode and target: mean of trial averages, lowest min, highest max."""
    df = df.rename(columns=str.strip)
    df["Mode"] = df["Mode"].str.strip()
    g = df.groupby(["Mode", "targetRPS"]).agg(avg=("AVG_RPS", "mean"), lo=("MIN_RPS", "min"), hi=("MAX_RPS", "max"))
    return g.reset_index()


def plot(s, out):
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(9, 8), sharex=True, height_ratios=[3, 2])
    t = s["targetRPS"].unique()
    top.plot(t, t, "k--", lw=1, label="Target")
    bottom.axhline(0, color="k", ls="--", lw=1)
    for mode in ("OFF", "ON"):
        m = s[s["Mode"] == mode]
        if m.empty:
            continue
        c, label = COLORS[mode], LABELS[mode]
        top.fill_between(m["targetRPS"], m["lo"], m["hi"], color=c, alpha=0.2)
        top.plot(m["targetRPS"], m["avg"], "o-", color=c, label=f"{label}: avg, band = min..max")
        err = m["avg"] - m["targetRPS"]
        bottom.errorbar(m["targetRPS"], err, yerr=[m["avg"] - m["lo"], m["hi"] - m["avg"]],
                        fmt="o-", color=c, capsize=4, label=f"{label}: mean |err| {err.abs().mean():.2f} RPS")
    top.set_ylabel("Flywheel RPS")
    top.set_title("Flywheel speed: before vs after PIDF")
    top.legend()
    top.grid(alpha=0.3)
    bottom.set_xlabel("Target RPS")
    bottom.set_ylabel("Avg - target (RPS)")
    bottom.legend()
    bottom.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    print("saved", out)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    s = summarize(pd.concat(pd.read_csv(p) for p in sys.argv[1:]))
    print(s.to_string(index=False))
    plot(s, sys.argv[1].rsplit(".", 1)[0] + ".png")
