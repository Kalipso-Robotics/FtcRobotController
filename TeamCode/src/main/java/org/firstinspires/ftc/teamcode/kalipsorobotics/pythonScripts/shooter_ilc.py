"""Shooter ball-dip ILC: learn the next playback profile from ShooterILC_*.csv logs (robot: modules/shooter/ShooterILC).

One practice session = one ILC iteration:
  1. Record: ShooterILCTrainer (or TeleOp with ShooterConfig.ILC_LOG on) writes RobotLogs/ShooterILC_<date>.csv
  2. Pull:   adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs/ ~/OdometryLog/
  3. Learn:  python3 shooter_ilc.py learn ~/OdometryLog/ShooterILC_*.csv --profile current.csv --out next.csv \\
                 [--prev-report last/learn_report.json] [--kf 0.0158 --kp 0.1425]
  4. Push:   adb push next.csv /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/OdometryLog/ilc_profile.csv
             and copy kf_out / kp_out from learn_report.json into ShooterConfig (next.csv assumes kf_out). On a
             "revert" they are the older session's values. "accepted" = the new profile passed the held-out gate.
             Keep each session's next.csv + learn_report.json in its own folder: the report script plots them all.
  python3 shooter_ilc.py selftest [outdir]   simulated flywheel, 5 iterations, asserts the ILC helps (no robot needed)

What learn does:
  - Volleys: rows 0..1.6 s after PushBall commands the stopper open, on 20 ms bins of relative error e = (target - rps) / target.
    A volley with a loop gap over 60 ms is dropped.
  - Model: first-order fit  tau dw/dt = K p(t - d loops) - w  (p = rawPower, already voltage-normalized) on loop rows
    outside volleys; d from cross-correlation. A volley's disturbance = the model's residual, per 20 ms bin. All
    simulation runs at the logged loop rate, so kP is judged at the robot's real sample time.
  - ILC (norm-optimal): du = -(G'G + rho I)^-1 G' e for the median volley error e, G = the fitted closed loop lifted
    over the 80 bins (so du leads the dip by the delay d); u+ = Q(u + gamma du), Q = 3-bin moving average. Error bins
    under half the 0.71 RPS hub step count as zero (noise, not dip).
  - kF bleed: the between-volley fit's 1/K is the kF those holds needed (steady power per RPS); move kF there (max 5%).
    Any steady offset u learned (its recovered tail) is taken out, so u is only the dip shape and ends at 0.
  - Gain tuner, only once the ILC update is small: simulate kP 0.5x..2x with the learned u, 0.71 RPS quantization and
    every volley's disturbance; J = sum e^2 + 10 * overshoot^2; step at most 25% toward the best, and only if it cuts
    J by 3% (a flat J is session noise).
  - Do-no-harm gate: learn on even volleys, replay odd volleys' disturbances with the old and new profile; accept only if
    the median IAE drops and no (tagCount, tagSize) class gets >2% worse. Else halve gamma once, else keep the old profile.
    With --prev-report: if this session's measured IAE is >10% worse than that session's, revert to that report's input.

Data protocol (portfolio sessions):
  - Battery >= 12.5 V at the start.
  - Phases in alternating blocks: OPEN_LOOP PID PIDF PIDF_ILC PIDF_ILC_TUNED, then again.
  - Near / mid / far LUT RPS x ~10 volleys per phase. Ball count, size and order from a randomized sheet; tag each
    volley in the Trainer (dpad count, X size). Untagged TeleOp logs count toward the median but not the gate.
"""
import json
import os
import sys

import numpy as np
import pandas as pd

BIN_MS = 20
NBINS = 80
QUANT = 0.71  # hub velocity step, RPS
MAX_GAP_MS = 60
GAMMA = 0.5
KF_STEP = 0.05
KP_STEP = 0.25
KP_MIN_GAIN = 0.97  # the best kP must cut the simulated cost 3% to move
TUNE_WHEN_DU_RMS = 0.01
LAMBDA_OVERSHOOT = 10
RHO = 0.1  # ILC step regularization, relative to G's average gain
GATE_NOISE = 1.02
REVERT_MARGIN = 1.1  # session IAE noise between sessions is ~10%
MAX_POWER = 0.15  # ShooterConfig.ILC_MAX_POWER


# ---------------------------------------------------------------- loading

def load(paths):
    dfs = []
    for i, p in enumerate(paths):
        d = pd.read_csv(p)
        d.columns = d.columns.str.strip()
        d["src"] = i
        dfs.append(d)
    df = pd.concat(dfs, ignore_index=True)
    df["tagSize"] = df["tagSize"].fillna("").astype(str)
    df["mode"] = df["mode"].astype(str)
    return df


def in_window(df):
    return (df.volleyId > 0) & (df.msSinceFeed >= 0) & (df.msSinceFeed < NBINS * BIN_MS)


def volleys(df):
    """One dict per complete volley window: rps / error on NBINS 20 ms bins, plus the raw loop rows (for the model)."""
    out = []
    centers = np.arange(NBINS) * BIN_MS + BIN_MS / 2
    for (src, vid), g in df[in_window(df) & (df.target > 0)].groupby(["src", "volleyId"]):
        g = g.sort_values("t_ms")
        if g.msSinceFeed.max() < (NBINS - 2) * BIN_MS or g.t_ms.diff().max() > MAX_GAP_MS:
            continue
        T = float(g.target.median())
        rps = np.interp(centers, g.msSinceFeed, g.rps)
        count = int(g.tagCount.iloc[0])
        out.append(dict(src=src, vid=int(vid), mode=g["mode"].iloc[0], T=T, rps=rps, e=(T - rps) / T,
                        raw=dict(ms=g.msSinceFeed.to_numpy(float), w=g.rps.to_numpy(float), p=g.rawPower.to_numpy(float)),
                        tag=f"{count}{g.tagSize.iloc[0]}" if count > 0 else "",
                        iae=float(np.sum(np.abs(T - rps)) * BIN_MS / 1000)))
    return out


def segments(df):
    """Gap-free runs of loop rows per file. quiet = outside any volley window with the flywheel driven."""
    for _, g in df.groupby("src"):
        g = g.sort_values("t_ms").drop_duplicates("t_ms")
        cuts = np.where(np.diff(g.t_ms.to_numpy()) > MAX_GAP_MS)[0] + 1
        for idx in np.split(np.arange(len(g)), cuts):
            h = g.iloc[idx]
            if len(h) < 20:
                continue
            quiet = (~in_window(h) & (h.rawPower > 0) & (h.target > 0)).to_numpy()
            yield dict(t=h.t_ms.to_numpy(float), T=h.target.to_numpy(float), w=h.rps.to_numpy(float),
                       p=h.rawPower.to_numpy(float), quiet=quiet)


# ---------------------------------------------------------------- model (at the logged loop rate)

def estimate_delay(segs, max_lag=6):
    """Loops between a power change and the RPS answering it (cross-correlation of the changes)."""
    score = np.zeros(max_lag + 1)
    for s in segs:
        dp, dw = np.diff(s["p"]), np.diff(s["w"])
        for lag in range(1, max_lag + 1):
            if len(dp) > lag:
                score[lag] += np.dot(dp[:-lag], dw[lag:])
    return int(np.argmax(score[1:]) + 1)


def fit_model(segs, d):
    """tau * dw/dt = K * p(t - d loops) - w, least squares on quiet loop rows."""
    X, y, dts = [], [], []
    for s in segs:
        t, w, p, q = s["t"], s["w"], s["p"], s["quiet"]
        dt = np.diff(t) / 1000
        dts.extend(dt)
        k = np.arange(d, len(w) - 1)
        k = k[q[k] & q[k + 1] & q[k - d]]
        X.append(np.column_stack([p[k - d + 1], -w[k]]))  # power sent d-1 loops before, acting over dt
        y.append((w[k + 1] - w[k]) / dt[k])
    (alpha, beta), *_ = np.linalg.lstsq(np.vstack(X), np.concatenate(y), rcond=None)
    return dict(alpha=float(alpha), beta=float(beta), d=d, tau_s=float(1 / beta), K=float(alpha / beta),
                loop_ms=float(np.median(dts) * 1000))


def disturbance(v, m):
    """What the balls did: the model's residual over the volley's loop rows, summed per 20 ms bin (RPS per bin)."""
    ms, w, p = v["raw"]["ms"], v["raw"]["w"], v["raw"]["p"]
    d, dt = m["d"], np.diff(ms) / 1000
    k = np.arange(len(w) - 1)
    r = w[k + 1] - w[k] - dt * (m["alpha"] * p[np.maximum(k - d + 1, 0)] - m["beta"] * w[k])
    return np.bincount(np.minimum((ms[k] // BIN_MS).astype(int), NBINS - 1), weights=r, minlength=NBINS)


def simulate(m, T, kf, kp, u, dist, w0=None, quant=True):
    """Closed loop at the robot's loop rate, the way KMotor.goToRPS runs: PIDF clamped to [0, 1], + u[bin]*kF*T,
    clamp [-1, 1]. Each bin's disturbance is spread over its loops. Returns RPS at the NBINS bin centers."""
    dt = m["loop_ms"]
    w = T if w0 is None else w0
    hist = [kf * T] * m["d"]
    out = np.empty(NBINS)
    b, t = 0, 0.0
    while b < NBINS:
        k = int(t // BIN_MS)
        if t >= b * BIN_MS + BIN_MS / 2:
            out[b] = w
            b += 1
        meas = np.round(w / QUANT) * QUANT if quant else w
        extra = np.clip(u[k] * kf * T, -MAX_POWER, MAX_POWER) if k < len(u) else 0
        hist.append(np.clip(np.clip(kf * T + kp * (T - meas), 0, 1) + extra, -1, 1))
        w += dt / 1000 * (m["alpha"] * hist[-m["d"]] - m["beta"] * w) + (dist[k] * dt / BIN_MS if k < NBINS else 0)
        t += dt
    return out


def iae(T, w):
    return float(np.sum(np.abs(T - w)) * BIN_MS / 1000)


def cost(T, w):
    return float(np.sum((T - w) ** 2) + LAMBDA_OVERSHOOT * max(0.0, np.max(w - T)) ** 2)


# ---------------------------------------------------------------- learning

def lifted(m, T, kf, kp):
    """G[i, j] = change of relative error at bin i per unit u at bin j (closed loop, linear: Toeplitz of one impulse)."""
    h = 0.01
    base = simulate(m, T, kf, kp, np.zeros(NBINS), np.zeros(NBINS), quant=False)
    imp = np.zeros(NBINS)
    imp[0] = h
    g = -(simulate(m, T, kf, kp, imp, np.zeros(NBINS), quant=False) - base) / T / h
    i, j = np.indices((NBINS, NBINS))
    return np.where(i >= j, g[np.clip(i - j, 0, NBINS - 1)], 0)


def ilc_step(u, vs, gamma, m, kf, kp):
    """Norm-optimal ILC: du minimizes |e + G du|^2 + RHO |du|^2 for the median volley error; u+ = Q(u + gamma du).
    G is causal, so du boosts power ahead of the dip (the model's delay d is inside G)."""
    T = float(np.median([v["T"] for v in vs]))
    e = np.median([v["e"] for v in vs], axis=0)
    e = np.where(np.abs(e) < QUANT / 2 / T, 0, e)  # under half a hub step = noise
    G = lifted(m, T, kf, kp)
    GtG = G.T @ G
    du = -np.linalg.solve(GtG + RHO * np.mean(np.diag(GtG)) * np.eye(NBINS), G.T @ e)
    x = np.clip(u + gamma * du, -MAX_POWER / (kf * T), MAX_POWER / (kf * T))  # the robot clamps there anyway
    padded = np.concatenate([[x[0]], x, [x[-1]]])
    return np.convolve(padded, np.ones(3) / 3, "valid")


def held_out(vs, m, kf, kp, u_old, u_new):
    """Replay each volley's disturbance with both profiles. {tag: {'old': [iae..], 'new': [iae..]}}"""
    res = {}
    for v in vs:
        dist = disturbance(v, m)
        r = res.setdefault(v["tag"] or "untagged", {"old": [], "new": []})
        r["old"].append(iae(v["T"], simulate(m, v["T"], kf, kp, u_old, dist, v["rps"][0])))
        r["new"].append(iae(v["T"], simulate(m, v["T"], kf, kp, u_new, dist, v["rps"][0])))
    return res


def gate_ok(res):
    """Overall median IAE drops and no tag class gets worse by more than GATE_NOISE (a class may hold only 1-2 volleys)."""
    tagged = {k: r for k, r in res.items() if k != "untagged"} or res
    old = np.concatenate([r["old"] for r in tagged.values()]) if tagged else []
    new = np.concatenate([r["new"] for r in tagged.values()]) if tagged else []
    return bool(tagged) and np.median(new) < np.median(old) and all(
        np.median(r["new"]) <= GATE_NOISE * np.median(r["old"]) for r in tagged.values())


def tune_kp(vs, m, kf, kp, u):
    cands = kp * np.geomspace(0.5, 2, 13)
    J = [sum(cost(v["T"], simulate(m, v["T"], kf, c, u, disturbance(v, m), v["rps"][0])) for v in vs) for c in cands]
    best = float(cands[int(np.argmin(J))])
    if min(J) > KP_MIN_GAIN * J[len(cands) // 2]:  # cands[6] == kp; a flat cost is session noise: stay put
        return kp, best
    return float(kp + np.clip(best - kp, -KP_STEP * kp, KP_STEP * kp)), best


def read_profile(path):
    u = np.zeros(NBINS)
    if path and os.path.exists(path):
        p = pd.read_csv(path)
        for b, val in zip(p["bin"], p["u"]):
            if 0 <= b < NBINS:
                u[int(b)] = val
    return u


def write_profile(path, u):
    pd.DataFrame({"bin": np.arange(len(u)), "u": np.round(u, 5)}).to_csv(path, index=False)


def learn(df, u, kf, kp, prev=None, gamma=GAMMA):
    vs = volleys(df)
    if len(vs) < 4:
        raise SystemExit(f"only {len(vs)} complete volleys; need 4+")
    segs = list(segments(df))
    d = estimate_delay(segs)
    m = fit_model(segs, d)
    ilc_vs = [v for v in vs if v["mode"].startswith("PIDF_ILC")] or vs
    session_iae = float(np.mean([v["iae"] for v in ilc_vs]))
    report = dict(n_volleys=len(vs), model=m, d=d, kf_in=kf, kp_in=kp, session_iae=session_iae,
                  profile_in=u.tolist(), iteration=(prev or {}).get("iteration", -1) + 1)

    if prev and session_iae > REVERT_MARGIN * prev["session_iae"]:
        u_prev = np.array(prev["profile_in"])
        report.update(accepted=False, reason="revert: session IAE worse than previous session", gamma=0,
                      kf_out=prev["kf_in"], kp_out=prev["kp_in"], profile_out=u_prev.tolist(), per_tag={},
                      predicted_iae=float("nan"), tuned=False)
        return u_prev, report

    even, odd = vs[0::2], vs[1::2]
    res, u_try = {}, u
    for g in (gamma, gamma / 2):
        u_try = ilc_step(u, even, g, m, kf, kp)
        res = held_out(odd, m, kf, kp, u, u_try)
        if gate_ok(res):
            break
    else:
        g = 0
    accepted = g > 0
    u_new = ilc_step(u, vs, g, m, kf, kp) if accepted else u

    kf_out, kp_out, tuned, best_kp = kf, kp, False, None
    kf_need = 1 / m["K"]  # steady power per RPS of the between-volley rows; far less noisy than rawPower/rps of 0.71-step RPS
    if np.isfinite(kf_need):
        kf_out = float(np.clip(kf_need, kf * (1 - KF_STEP), kf * (1 + KF_STEP)))
    # Steady offset belongs to kF, not u: the recovered tail of the window must sit at 0 (no power step when it ends)
    u_new = u_new - np.median(u_new[-NBINS // 4:])
    du_rms = float(np.sqrt(np.mean((u_new - u) ** 2)))
    if du_rms < TUNE_WHEN_DU_RMS:  # ILC has converged (or the gate kept the profile): tune kP around it
        kp_out, best_kp = tune_kp(vs, m, kf_out, kp, u_new)
        tuned = True
    pred = [iae(v["T"], simulate(m, v["T"], kf_out, kp_out, u_new, disturbance(v, m), v["rps"][0])) for v in vs]
    report.update(accepted=accepted, gamma=g, reason="ok" if accepted else "gate failed twice: kept old profile",
                  kf_out=kf_out, kp_out=kp_out, kf_steady=kf_need, tuned=tuned, best_kp=best_kp, du_rms=du_rms,
                  per_tag=res, profile_out=u_new.tolist(), predicted_iae=float(np.mean(pred)))
    return u_new, report


# ---------------------------------------------------------------- selftest

class FakeFlywheel:
    """Robot loop at ~12 ms: true plant first order, power acts one loop late, 0.71 RPS encoder steps, ball dips."""
    TAU, KF_TRUE = 0.30, 0.0163

    def __init__(self, rng):
        self.rng, self.w, self.p_late, self.t = rng, 0.0, 0.0, 0.0
        self.feed_ms, self.vid, self.balls, self.rows = -1, 0, [], []

    def volley(self, count):
        self.feed_ms, self.vid = self.t, self.vid + 1
        sizes = self.rng.choice(["big", "small"], count)
        times = self.t + 100 + self.rng.uniform(0, 40) + np.arange(count) * self.rng.normal(250, 25, count)
        self.balls = list(zip(times, [6.0 if s == "big" else 3.5 for s in sizes]))
        return "big" if (sizes == "big").mean() >= 0.5 else "small"

    def run(self, ms, T, mode, kf, kp, u, tag=(0, "")):
        end = self.t + ms
        while self.t < end:
            dt = self.rng.uniform(10, 14)
            meas = np.round(self.w / QUANT) * QUANT
            since = self.t - self.feed_ms if self.feed_ms >= 0 else -1
            if mode == "OPEN_LOOP":
                raw = T / 77
            else:
                raw = np.clip(kf * T + kp * (T - meas), 0, 1)
                if mode.startswith("PIDF_ILC") and 0 <= since < len(u) * BIN_MS:
                    raw += np.clip(u[int(since // BIN_MS)] * kf * T, -MAX_POWER, MAX_POWER)
            p = np.clip(raw, -1, 1)
            self.rows.append((round(self.t), mode, T, meas, raw, p, 12.5, round(since), self.vid, *tag))
            hit = sum(mag * (dt / 60) for bt, mag in self.balls if bt <= self.t < bt + 60)
            self.w += dt / 1000 / self.TAU * (self.p_late / self.KF_TRUE - self.w) - hit
            self.p_late = p
            self.t += dt

    def csv(self, path):
        cols = "t_ms,mode,target,rps,rawPower,power,voltage,msSinceFeed,volleyId,tagCount,tagSize".split(",")
        pd.DataFrame(self.rows, columns=cols).to_csv(path, index=False)


def session(rng, modes, kf, kp, u, volleys_per=8):
    fw = FakeFlywheel(rng)
    for mode in modes:
        for T in (36.6, 40.1, 41.1):
            fw.run(400, 0, mode, kf, kp, u)  # coast, then a logged spin-up
            fw.run(2500, T, mode, kf, kp, u)
            for _ in range(volleys_per):
                count = int(rng.integers(1, 4))
                size = fw.volley(count)
                fw.run(1800, T, mode, kf, kp, u, (count, size))
    return fw


def benchmark(kf, kp, u):
    """Mean volley IAE on one fixed ball sequence, so profiles are compared on the same balls (not learned from)."""
    fw = session(np.random.default_rng(999), ["PIDF_ILC"], kf, kp, u)
    return float(np.mean([v["iae"] for v in volleys(load_rows(fw))]))


def load_rows(fw):
    cols = "t_ms,mode,target,rps,rawPower,power,voltage,msSinceFeed,volleyId,tagCount,tagSize".split(",")
    df = pd.DataFrame(fw.rows, columns=cols)
    df["src"] = 0
    return df


def selftest(outdir):
    os.makedirs(outdir, exist_ok=True)
    rng = np.random.default_rng(7)
    kf, kp, u, prev, iaes, preds = 0.0158, 0.1425, np.zeros(NBINS), None, [], []
    for it in range(6):
        modes = ["OPEN_LOOP", "PID", "PIDF"] if it == 0 else ["PIDF_ILC_TUNED" if it == 5 else "PIDF_ILC"]
        fw = session(rng, modes, kf, kp, u)
        path = os.path.join(outdir, f"ShooterILC_sim_iter{it}.csv")
        fw.csv(path)
        df = load([path])
        iaes.append(benchmark(kf, kp, u))
        u, rep = learn(df[df["mode"].str.startswith("PIDF")], u, kf, kp, prev)
        preds.append(rep["predicted_iae"])
        with open(os.path.join(outdir, f"learn_report_iter{it}.json"), "w") as f:
            json.dump(rep, f, indent=1)
        write_profile(os.path.join(outdir, f"ilc_profile_iter{it + 1}.csv"), u)
        print(f"iter {it}: benchmark IAE {iaes[-1]:.3f} RPS*s  session {rep['session_iae']:.3f}  accepted={rep['accepted']} gamma={rep['gamma']} "
              f"kF {rep['kf_in']:.5f}->{rep['kf_out']:.5f} kP {rep['kp_in']:.4f}->{rep['kp_out']:.4f} "
              f"du_rms={rep['du_rms']:.4f} tau={rep['model']['tau_s']:.3f}s d={rep['d']}")
        kf, kp = rep["kf_out"], rep["kp_out"]
        prev = rep
    plot_selftest(iaes, preds, os.path.join(outdir, "selftest_iae.png"))
    assert iaes[-1] < 0.9 * iaes[0], f"ILC + tuning did not cut benchmark IAE by 10%: {iaes}"
    assert any(json.load(open(os.path.join(outdir, f"learn_report_iter{i}.json")))["accepted"] for i in range(5))
    print("selftest PASS")


def plot_selftest(iaes, preds, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.plot(range(len(iaes)), iaes, "o-", color="#2e86ab", label="simulated robot, fixed benchmark balls")
    ax.plot(range(1, len(preds) + 1), preds, "s--", color="#d1495b", label="learner's model prediction")
    ax.set_xlabel("ILC iteration (session)")
    ax.set_ylabel("Volley IAE (RPS*s)")
    ax.set_title("Simulation before hardware: ball-dip IAE per ILC iteration")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    print("saved", out)


def main(argv):
    if len(argv) < 2 or argv[1] not in ("learn", "selftest"):
        sys.exit(__doc__)
    if argv[1] == "selftest":
        return selftest(argv[2] if len(argv) > 2 else "ilc_selftest")
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("csvs", nargs="+")
    ap.add_argument("--profile", default=None, help="the profile the robot ran (bin,u); missing = zeros")
    ap.add_argument("--out", default="next.csv")
    ap.add_argument("--prev-report", default=None)
    ap.add_argument("--kf", type=float, default=0.0158)
    ap.add_argument("--kp", type=float, default=0.1425)
    a = ap.parse_args(argv[2:])
    prev = json.load(open(a.prev_report)) if a.prev_report else None
    u, rep = learn(load(a.csvs), read_profile(a.profile), a.kf, a.kp, prev)
    write_profile(a.out, u)
    rep_path = os.path.join(os.path.dirname(os.path.abspath(a.out)), "learn_report.json")
    with open(rep_path, "w") as f:
        json.dump(rep, f, indent=1)
    print(json.dumps({k: rep[k] for k in ("accepted", "reason", "gamma", "d", "kf_in", "kf_out", "kp_in", "kp_out",
                                          "session_iae", "predicted_iae")}, indent=1))
    for tag, r in rep["per_tag"].items():
        print(f"  held-out {tag:>8}: median IAE {np.median(r['old']):.3f} -> {np.median(r['new']):.3f} (n={len(r['old'])})")
    print("wrote", a.out, "and", rep_path)


if __name__ == "__main__":
    main(sys.argv)
