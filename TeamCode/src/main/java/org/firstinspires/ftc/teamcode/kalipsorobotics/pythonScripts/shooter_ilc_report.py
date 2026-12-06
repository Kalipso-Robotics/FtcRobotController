"""Portfolio figures for the shooter ILC: how flywheel RPS error improves phase by phase.

usage: python3 shooter_ilc_report.py ShooterILC_*.csv --reports s1/learn_report.json s2/learn_report.json ... [--out figs]
  CSVs: ShooterILCTrainer logs, each row tagged with its phase (mode). Reports: shooter_ilc.py learn outputs, any order.
Writes to --out (default: next to the first CSV):
  1 phase_dip.png          RPS - target vs ms since the feed, median line + IQR band per phase
  2 phase_metrics.png/.csv dip depth, recovery, IAE, overshoot, steady RMS, spin-up time per phase
  3 iae_vs_iteration.png   measured volley IAE per ILC session, with the learner's model prediction
  4 u_profiles.png         the learned profile u[k] after each session
  5 heldout_per_tag.png    held-out gate: old vs new profile IAE per ball tag (latest session with a gate)
  6 model_vs_measured.png  the fitted flywheel model replaying the median volley vs the measured volleys
"""
import argparse
import json
import os
import warnings

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import shooter_ilc as ilc

PHASES = ["OPEN_LOOP", "PID", "PIDF", "PIDF_ILC", "PIDF_ILC_TUNED", "TELEOP"]
COLORS = dict(zip(PHASES, ["#d1495b", "#edae49", "#2e86ab", "#00798c", "#3d5a80", "#8d99ae"]))
warnings.filterwarnings("ignore", "All-NaN slice")  # a phase that never recovers (open loop) is a NaN, on purpose
TOL_RPS = 0.75  # KpTuner.TOLERANCE_RPS
HOLD_MS = 150
MS = np.arange(ilc.NBINS) * ilc.BIN_MS + ilc.BIN_MS / 2


def held_ms(err, dt_ms, start=0):
    """First time from start after which |err| <= TOL_RPS holds HOLD_MS; NaN if never."""
    need = int(np.ceil(HOLD_MS / dt_ms))
    ok = np.abs(err[start:]) <= TOL_RPS
    for i in range(len(ok) - need + 1):
        if ok[i:i + need].all():
            return i * dt_ms
    return np.nan


def phase_order(modes):
    return [p for p in PHASES if p in modes] + sorted(set(modes) - set(PHASES))


def plot_dip(vs, out):
    fig, ax = plt.subplots(figsize=(9, 5))
    for mode in phase_order({v["mode"] for v in vs}):
        err = np.array([v["rps"] - v["T"] for v in vs if v["mode"] == mode])
        q1, med, q3 = np.percentile(err, [25, 50, 75], axis=0)
        c = COLORS.get(mode, "k")
        ax.fill_between(MS, q1, q3, color=c, alpha=0.18)
        ax.plot(MS, med, color=c, lw=2, label=f"{mode} (n={len(err)})")
    ax.axhspan(-TOL_RPS, TOL_RPS, color="k", alpha=0.06, label=f"±{TOL_RPS} RPS (one hub step)")
    ax.axhline(0, color="k", lw=0.8)
    ax.set(xlabel="ms since PushBall opens the stopper", ylabel="RPS - target",
           title="Flywheel ball dip per phase (median, band = IQR)")
    ax.legend()
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def metrics(df, vs):
    rows = []
    dt = ilc.BIN_MS
    for mode in phase_order({v["mode"] for v in vs} | set(df["mode"].unique())):
        mv = [v for v in vs if v["mode"] == mode]
        err = [v["rps"] - v["T"] for v in mv]
        rec = [held_ms(e, dt, int(np.argmin(e))) for e in err]  # from the bottom of the dip
        steady, spin = [], []
        for _, g in df[df["mode"] == mode].groupby("src"):
            g = g.sort_values("t_ms")
            t, T, w = g.t_ms.to_numpy(float), g.target.to_numpy(float), g.rps.to_numpy(float)
            change = np.r_[0, np.where(np.diff(T) != 0)[0] + 1]
            last = t[change[np.searchsorted(change, np.arange(len(t)), side="right") - 1]]
            quiet = ~ilc.in_window(g).to_numpy() & (T > 0) & (t - last > 1000)
            steady.extend(w[quiet] - T[quiet])
            for c in change:
                if c > 0 and T[c - 1] == 0 and T[c] > 0:  # spin-up from stopped
                    seg = slice(c, c + np.searchsorted(t[c:], t[c] + 3000))
                    spin.append(held_ms(w[seg] - T[seg], np.median(np.diff(t[seg]))))
        rows.append(dict(phase=mode, volleys=len(mv),
                         dip_rps=np.median([-e.min() for e in err]) if err else np.nan,
                         recovery_ms=np.nanmedian(rec) if err else np.nan,
                         iae_rps_s=np.median([v["iae"] for v in mv]) if mv else np.nan,
                         overshoot_rps=np.median([max(0, e.max()) for e in err]) if err else np.nan,
                         steady_rms_rps=float(np.sqrt(np.mean(np.square(steady)))) if steady else np.nan,
                         spinup_ms=np.nanmedian(spin) if spin else np.nan))
    return pd.DataFrame(rows)


def plot_table(m, out):
    fig, ax = plt.subplots(figsize=(11, 0.6 + 0.45 * len(m)))
    ax.axis("off")
    cells = m.round(3).astype(str).values
    tab = ax.table(cellText=cells, colLabels=list(m.columns), loc="center", cellLoc="center")
    tab.auto_set_font_size(False)
    tab.set_fontsize(9)
    tab.scale(1, 1.4)
    ax.set_title("Flywheel metrics per phase (medians over volleys)")
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def plot_iterations(reps, out):
    it = [r["iteration"] for r in reps]
    fig, ax = plt.subplots(figsize=(8, 4.5))
    ax.plot(it, [r["session_iae"] for r in reps], "o-", color="#2e86ab", label="measured (session's volleys)")
    ax.plot([i + 1 for i in it], [r.get("predicted_iae", np.nan) for r in reps], "s--", color="#d1495b",
            label="model prediction for the next session")
    for r in reps:
        if not r["accepted"]:
            ax.annotate("kept" if not r["reason"].startswith("revert") else "revert", (r["iteration"], r["session_iae"]),
                        textcoords="offset points", xytext=(0, 8), ha="center", fontsize=8)
    ax.set(xlabel="ILC iteration (practice session)", ylabel="Volley IAE (RPS*s)", title="Ball-dip IAE per ILC iteration")
    ax.legend()
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def plot_profiles(reps, out):
    fig, ax = plt.subplots(figsize=(9, 4.5))
    cmap = plt.get_cmap("viridis")
    for i, r in enumerate(reps):
        u = np.array(r["profile_out"])
        ax.plot(np.arange(len(u)) * ilc.BIN_MS, u, color=cmap(i / max(1, len(reps) - 1)),
                label=f"after session {r['iteration']}" + ("" if r["accepted"] else " (kept)"))
    ax.axhline(0, color="k", lw=0.8)
    ax.set(xlabel="ms since PushBall opens the stopper", ylabel="u  (extra power / (kF * target))",
           title="Learned ILC profile per iteration")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def plot_heldout(reps, out):
    r = next((r for r in reversed(reps) if r.get("per_tag")), None)
    fig, ax = plt.subplots(figsize=(9, 4.5))
    if r:
        tags = sorted(r["per_tag"])
        data, pos = [], []
        for i, t in enumerate(tags):
            data += [r["per_tag"][t]["old"], r["per_tag"][t]["new"]]
            pos += [3 * i, 3 * i + 1]
        bp = ax.boxplot(data, positions=pos, widths=0.8, patch_artist=True)
        for j, b in enumerate(bp["boxes"]):
            b.set_facecolor("#d1495b" if j % 2 == 0 else "#2e86ab")
        ax.set_xticks([3 * i + 0.5 for i in range(len(tags))], tags)
        ax.legend([bp["boxes"][0], bp["boxes"][1]], ["old profile", "new profile"])
        ax.set_title(f"Held-out volleys (odd), session {r['iteration']}: "
                     f"{'accepted' if r['accepted'] else 'rejected'} (gamma {r['gamma']})")
    ax.set(xlabel="ball tag (count, size)", ylabel="replayed volley IAE (RPS*s)")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def plot_model(df, vs, kf, kp, out):
    segs = list(ilc.segments(df))
    m = ilc.fit_model(segs, ilc.estimate_delay(segs))
    T = float(np.median([v["T"] for v in vs]))
    dist = np.median([ilc.disturbance(v, m) for v in vs], axis=0)
    u = np.zeros(ilc.NBINS)
    err = np.array([v["rps"] - v["T"] for v in vs])
    fig, ax = plt.subplots(figsize=(9, 4.5))
    ax.fill_between(MS, *np.percentile(err, [25, 75], axis=0), color="#2e86ab", alpha=0.2, label="measured IQR")
    ax.plot(MS, np.median(err, axis=0), color="#2e86ab", lw=2, label="measured median")
    ax.plot(MS, ilc.simulate(m, T, kf, kp, u, dist) - T, "--", color="#d1495b", lw=2,
            label=f"model (tau {m['tau_s']:.2f} s, K {m['K']:.1f} RPS/power, delay {m['d']} loops)")
    ax.axhline(0, color="k", lw=0.8)
    ax.set(xlabel="ms since PushBall opens the stopper", ylabel="RPS - target",
           title="Fitted flywheel model vs measured volleys (no-ILC phases)")
    ax.legend()
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csvs", nargs="+")
    ap.add_argument("--reports", nargs="*", default=[])
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    out = a.out or os.path.dirname(os.path.abspath(a.csvs[0]))
    os.makedirs(out, exist_ok=True)
    df = ilc.load(a.csvs)
    vs = ilc.volleys(df)
    reps = sorted((json.load(open(p)) for p in a.reports), key=lambda r: r["iteration"])
    kf, kp = (reps[0]["kf_in"], reps[0]["kp_in"]) if reps else (0.0158, 0.1425)

    plot_dip(vs, os.path.join(out, "phase_dip.png"))
    m = metrics(df, vs)
    print(m.to_string(index=False))
    m.to_csv(os.path.join(out, "phase_metrics.csv"), index=False)
    plot_table(m, os.path.join(out, "phase_metrics.png"))
    plot_iterations(reps, os.path.join(out, "iae_vs_iteration.png"))
    plot_profiles(reps, os.path.join(out, "u_profiles.png"))
    plot_heldout(reps, os.path.join(out, "heldout_per_tag.png"))
    no_ilc = [v for v in vs if v["mode"] in ("PIDF", "TELEOP")] or vs
    plot_model(df[df["mode"].isin({v["mode"] for v in no_ilc})], no_ilc, kf, kp,
               os.path.join(out, "model_vs_measured.png"))
    print("saved 6 figures + phase_metrics.csv to", out)


if __name__ == "__main__":
    main()
