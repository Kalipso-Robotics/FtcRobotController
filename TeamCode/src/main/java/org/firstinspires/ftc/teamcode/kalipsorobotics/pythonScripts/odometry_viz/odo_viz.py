#!/usr/bin/env python3
"""Draw a CompareOdometryTest run on the BIOBUZZ field: one page (replay, hover) and one PNG.

    python3 odo_viz.py                     newest OdoCompare_*.csv under ~/RobotLogs
    python3 odo_viz.py run.csv             that run
    python3 odo_viz.py --demo              synthetic run, to see the visuals without a robot
    python3 odo_viz.py --selftest          check the parser and the scoring

    --start X,Y,DEG   where the start mark is on the field (mm, own-alliance frame). The test logs
                      from (0,0), so the log can't know. Default: the first tile corner.
    --blue            the run was in the Blue frame (field drawn from the same top view)
    --parked          the robot was parked back on the mark, but A was never pressed: score it anyway

Reads OdoCompare v1 and v2. Python 3 only, no packages; the PNG needs Google Chrome.
"""
import argparse, csv, json, math, random, subprocess, sys, tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
LOGS = Path.home() / "RobotLogs"
CHROME = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"

FIELD = 142 * 25.4                     # FieldConfig.FIELD_MM
TILE_CORNER = FIELD / 2 - 2 * 609.6    # first tile seam crossing; 4 tiles on is one too (the CHECK mark)
PARK_MM = 10                           # hand-parking tolerance: closer than this is a tie
MIN_LAP_MM = 1000                      # shorter than this is a stationary button press

# key, name, what it is, CSV columns (v3, v1), E-row error prefix (v3, v1)
ALGOS = [
    ("octo", "OctoQuad", "The board's own localizer", "board", "board"),
    ("whub", "Pods + hub IMU", "3 wheel pods, Control Hub heading", "whub", "whub"),
    ("fused", "Wheel + heading vote", "3 wheel pods, 2-of-3 heading vote", "wvote", "wocto"),
]
NAME = {a[0]: a[1] for a in ALGOS}
V1_THIRD = ("Pods + OctoQuad", "3 wheel pods, OctoQuad heading")   # v1 logs had no 2-of-3 vote


def num(s):
    try:
        v = float(s)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


# ---------------------------------------------------------------- parse

def driven(rows):
    """mm along the OctoQuad path, in 5 mm steps so standing still adds nothing."""
    total, at = 0.0, None
    for r in rows:
        p = num(r["board_x_f"]), num(r["board_y_f"])
        if None in p:
            continue
        d = math.dist(p, at) if at else 0.0
        if at is None or d > 5:
            total, at = total + d, p
    return total

def parse(path):
    """{'sim', 'version', 'start', 'laps': [{'rows', 'end', 'checks'}]}. A lap runs from a reset (B) to a TRIAL (A)."""
    run = {"sim": False, "version": None, "start": (0.0, 0.0, 0.0), "laps": []}
    cols = err_cols = None
    lap = {"rows": [], "checks": [], "end": None}

    def keep_unscored():
        # after an A press, only a real drive since then counts as another lap
        if lap["rows"] and (lap["end"] is None or driven(lap["rows"][lap["n"]:]) >= MIN_LAP_MM):
            run["laps"].append(dict(lap, end=None))

    with open(path, newline="") as f:
        for r in csv.reader(f):
            if not r:
                continue
            line = ",".join(r)
            if line.startswith("#"):
                if "SYNTHETIC" in line:
                    run["sim"] = True
                elif line.startswith("# OdoCompare"):
                    run["version"] = line.split()[2]
                elif line.startswith("# start"):
                    kv = dict(p.split("=") for p in line.split()[2:])
                    run["start"] = tuple(float(kv[k]) for k in ("x", "y", "th"))
                elif line.startswith("# E rows:"):
                    err_cols = line.split(": ", 1)[1].replace("wfused_", "wvote_").split(",")
            elif r[0] == "type":
                cols = [c.replace("wfused_", "wvote_").replace("fused_src", "vote_src") for c in r]   # v2 names
            elif r[0] == "T" and cols and len(r) == len(cols):   # a cut-off last line is dropped
                lap["rows"].append(dict(zip(cols, r)))
            elif r[0] == "E" and err_cols and len(r) == len(err_cols):
                e = dict(zip(err_cols, r))
                if e["kind"] == "reset":
                    keep_unscored()
                    lap = {"rows": [], "checks": [], "end": None}
                elif e["kind"] == "CHECK":
                    lap["checks"].append((len(lap["rows"]) - 1, e))
                elif e["kind"] == "TRIAL" and lap["rows"]:
                    run["laps"].append({"rows": list(lap["rows"]), "checks": list(lap["checks"]), "end": e})
                    lap["end"], lap["n"] = e, len(lap["rows"])   # keeps counting from the same start if A is pressed again
    keep_unscored()
    if not cols:
        sys.exit(f"{path}: not an OdoCompare CSV (no column header)")
    return run


def csv_prefix(a, row):
    return a[3] if a[3] + "_x" in row else a[4]


# ---------------------------------------------------------------- analyse

def place(run, start, blue):
    """Logged pose -> top view of the field (Red frame: x right, y down, radians)."""
    lx, ly, lth = run["start"]
    at_origin = abs(lx) + abs(ly) < 1
    if start is None:
        start = (TILE_CORNER, TILE_CORNER, 0.0) if at_origin else (lx, ly, math.degrees(lth))
    sx, sy, rot = start[0], start[1], math.radians(start[2]) - lth
    c, s = math.cos(rot), math.sin(rot)

    def f(x, y, th):
        dx, dy = x - lx, y - ly
        X, Y, T = sx + dx * c - dy * s, sy + dx * s + dy * c, th + rot
        return (FIELD - X, FIELD - Y, T + math.pi) if blue else (X, Y, T)
    return f


def spans(flags, t):
    """[(from, to)] seconds where flags is True."""
    out, i = [], 0
    while i < len(flags):
        if flags[i]:
            j = i
            while j + 1 < len(flags) and flags[j + 1]:
                j += 1
            out.append((t[i], t[j]))
            i = j
        i += 1
    return out


def hub_dead(rows):
    """Per row: the hub IMU gave nothing usable. Invalid, a run of exact 0.0 (v1 logged failed reads as
    0 deg), or one repeated value (frozen) while the OctoQuad turned more than 1 deg or right before a dead stretch."""
    yaw = [num(r["hub_yaw"]) for r in rows]
    dead = [r["hub_valid"] == "0" or y is None for r, y in zip(rows, yaw)]
    i, repeats = 0, []
    while i < len(rows):
        j = i
        while j + 1 < len(rows) and yaw[j + 1] == yaw[i]:
            j += 1
        if j - i >= 5 and yaw[i] is not None:
            repeats.append((i, j))
            h = [v for v in (num(r["head_octo"]) for r in rows[i:j + 1]) if v is not None]
            turned = h and max(h) - min(h) > math.radians(1)
            if turned or (yaw[i] == 0.0 and i > 0):
                dead[i:j + 1] = [True] * (j - i + 1)
        i = j + 1
    for i, j in repeats:
        if j + 1 < len(rows) and dead[j + 1]:
            dead[i:j + 1] = [True] * (j - i + 1)
    return dead


def errors(e):
    """mm and degrees off the mark, per algorithm, from an E row."""
    out = {}
    for a in ALGOS:
        p = "err_" + (a[3] if "err_" + a[3] + "_x" in e else a[4])
        x, y, th = num(e[p + "_x"]), num(e[p + "_y"]), num(e[p + "_th"])
        out[a[0]] = None if x is None or y is None else {
            "x": x, "y": y, "mm": math.hypot(x, y), "deg": None if th is None else math.degrees(th)}
    return out


def analyse_lap(lap, run, put, parked):
    rows = [r for r in lap["rows"] if all(num(r[csv_prefix(a, r) + c]) is not None for a in ALGOS for c in ("_x", "_y", "_th"))]
    if len(rows) < 2:
        return None
    t0 = int(rows[0]["t_ns"])
    t = [(int(r["t_ns"]) - t0) / 1e9 for r in rows]
    raw = {a[0]: [tuple(num(r[csv_prefix(a, r) + c]) for c in ("_x", "_y", "_th")) for r in rows] for a in ALGOS}

    dist = driven(rows)
    if dist < MIN_LAP_MM:
        return None

    end = errors(lap["end"]) if lap["end"] else None
    truth = tuple(num(lap["end"]["truth_" + k]) for k in "xy") if lap["end"] else run["start"][:2]
    if end is None and parked:
        end = {k: {"x": p[-1][0] - truth[0], "y": p[-1][1] - truth[1],
                   "mm": math.hypot(p[-1][0] - truth[0], p[-1][1] - truth[1]),
                   "deg": math.degrees(math.remainder(p[-1][2] - run["start"][2], 2 * math.pi))} for k, p in raw.items()}
    dead = hub_dead(rows)
    src = [r.get("vote_src", "o") for r in rows]

    heads = {k: [num(r["head_" + k]) for r in rows] for k in ("octo", "hub", "pod")}

    def off_octo(k):
        return [None if a is None or b is None else round(math.degrees(a - b), 3) for a, b in zip(heads[k], heads["octo"])]
    hub = [None if d else v for v, d in zip(off_octo("hub"), dead)]

    step = max(1, len(rows) // 1600)
    idx = sorted(set(range(0, len(rows), step)) | {len(rows) - 1})
    check = None
    if lap["checks"]:
        i, e = lap["checks"][-1]
        tx, ty = num(e["truth_x"]), num(e["truth_y"])
        check = {"t": max(0.0, (int(lap["rows"][max(i, 0)]["t_ns"]) - t0) / 1e9), "err": errors(e), "at": put(tx, ty, 0)[:2],
                 "mm": math.hypot(tx - run["start"][0], ty - run["start"][1])}
    pick = lambda v: [v[i] for i in idx]
    return {
        "t": [round(v, 3) for v in pick(t)],
        "pose": {k: [[round(q, 4) for q in put(*p)] for p in pick(v)] for k, v in raw.items()},
        "gap": {k: [round(math.hypot(p[0] - o[0], p[1] - o[1]), 2) for p, o in zip(pick(raw[k]), pick(raw["octo"]))] for k in ("whub", "fused")},
        "head": {"hub": pick(hub), "pod": pick(off_octo("pod"))},
        "dead": spans(dead, t), "deadSec": sum(b - a for a, b in spans(dead, t)),
        "switched": [list(s) for s in spans([c != "o" for c in src], t)],
        "dist": dist, "dur": t[-1], "end": end, "mark": put(*truth, 0)[:2], "check": check, "parked": bool(parked and not lap["end"]),
    }


def join(names):
    return names[0] if len(names) == 1 else ", ".join(names[:-1]) + " and " + names[-1]


def verdict(lap, NAME=NAME):
    """Headline and supporting lines, written from the numbers."""
    m = f"{lap['dist'] / 1000:.1f} m"
    notes = []
    if lap["end"] is None or any(v is None for v in lap["end"].values()):
        head = f"{m} driven, not scored"
        notes.append("Nobody pressed A on the start mark, so the log can't say which path is right. "
                     "The finish view shows how far apart the three ended.")
    else:
        rank = sorted(lap["end"], key=lambda k: lap["end"][k]["mm"])
        mm = {k: lap["end"][k]["mm"] for k in rank}
        tied = [k for k in rank if mm[k] - mm[rank[0]] < PARK_MM]
        if len(tied) == len(rank):
            head = f"All three finished within {PARK_MM} mm of each other after {m}"
        elif len(tied) > 1:
            head = f"{join([NAME[k] for k in tied])} tied at about {mm[rank[0]]:.0f} mm off after {m}"
            notes.append(f"They are under {PARK_MM} mm apart, which is about how well a robot can be parked by hand.")
        else:
            head = f"{NAME[rank[0]]} finished closest: {mm[rank[0]]:.0f} mm off after {m}"
        rest = [k for k in rank if k not in tied]
        if rest:
            notes.append(join([f"{NAME[k]} ended {mm[k]:.0f} mm off" for k in rest]) + ".")
        if lap["parked"]:
            notes.append("This assumes the robot was parked on the start mark; A was not pressed.")
        if lap["check"] is None:
            notes.append("No mid-lap check, so a distance scale error could be hidden.")
    if lap["deadSec"] > 0.3:
        notes.append(f"The hub IMU gave no usable data for {lap['deadSec']:.1f} s, so Pods + hub IMU isn't a fair test here.")
    return head, " ".join(notes)


def build(path, start=None, blue=False, parked=False):
    run = parse(path)
    put = place(run, start, blue)
    laps = [x for x in (analyse_lap(l, run, put, parked) for l in run["laps"]) if x]
    if not laps:
        sys.exit(f"{path}: no lap longer than {MIN_LAP_MM / 1000:.0f} m. Press B on the start mark, drive, park on it, press A.")
    algos = [{"key": a[0], "name": a[1], "what": a[2]} for a in ALGOS]
    if run["version"] == "v1":
        algos[2]["name"], algos[2]["what"] = V1_THIRD
    names = {a["key"]: a["name"] for a in algos}
    for l in laps:
        l["head_line"], l["notes"] = verdict(l, names)
    scored = [l for l in laps if l["end"] and all(l["end"].values())]
    avg = {a[0]: sum(l["end"][a[0]]["mm"] for l in scored) / len(scored) for a in ALGOS} if len(scored) > 1 else None
    out = any(not (0 <= p[0] <= FIELD and 0 <= p[1] <= FIELD) for l in laps for p in l["pose"]["octo"])
    return {"sim": run["sim"], "version": run["version"], "file": Path(path).name, "field": FIELD, "blue": blue,
            "algos": algos, "laps": laps, "avg": avg, "scored": len(scored),
            "avgDead": any(l["deadSec"] > 0.3 for l in scored),
            "placed": start is None and abs(run["start"][0]) + abs(run["start"][1]) < 1, "outside": out}


def write(data, out):
    html = (HERE / "odo_viz.html").read_text().replace("/*DATA*/null", json.dumps(data).replace("</", "<\\/"))
    out.write_text(html)
    png = out.with_suffix(".png")
    if not Path(CHROME).exists():
        print("Google Chrome not found: page written, no PNG")
        return
    png.unlink(missing_ok=True)
    with tempfile.TemporaryDirectory() as prof:
        subprocess.run([CHROME, "--headless", "--disable-gpu", "--hide-scrollbars", f"--user-data-dir={prof}", "--force-device-scale-factor=2",
                        "--window-size=1920,1080", f"--screenshot={png}", out.as_uri() + "#still"], capture_output=True, timeout=90)
    if not png.exists():
        print("Chrome did not write the PNG; the page is fine")


# ---------------------------------------------------------------- synthetic run

def synth(path, seed=7):
    """A v2 CSV with two laps. Made-up error sizes: it shows what the visuals look like, not how the robot does.
    Lap 1: the hub IMU drops out. Lap 2: a hit makes the OctoQuad heading jump, and the vote skips it."""
    rnd = random.Random(seed)
    E = 2438.4
    way = [(0, 0), (900, 0), (E, 0), (2560, 700), (2500, 1900), (1950, 2480), (900, 2520), (60, 2300), (-90, 1500), (150, 560),
           (700, 260), (1700, 250), (2230, 800), (2180, 1700), (1500, 2200), (700, 2130), (240, 1500), (120, 500), (0, 0)]

    def curve(i, u):   # Catmull-Rom
        p = [way[max(0, min(len(way) - 1, i + k))] for k in (-1, 0, 1, 2)]
        return tuple(0.5 * (2 * p[1][c] + (p[2][c] - p[0][c]) * u + (2 * p[0][c] - 5 * p[1][c] + 4 * p[2][c] - p[3][c]) * u * u
                            + (3 * p[1][c] - p[0][c] - 3 * p[2][c] + p[3][c]) * u ** 3) for c in (0, 1))
    fine = [curve(i, k / 60) for i in range(len(way) - 1) for k in range(60)] + [way[-1]]
    s = [0.0]
    for a, b in zip(fine, fine[1:]):
        s.append(s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    stop = s[120]   # way[2], the CHECK mark

    dt, V, A = 0.025, 1150.0, 1400.0
    prof, pos, v = [0.0] * 20, 0.0, 0.0
    for goal in (stop, s[-1]):
        while goal - pos > 0.5:
            v = min(v + A * dt, V, math.sqrt(2 * A * (goal - pos)) + 5)
            pos = min(goal, pos + v * dt)
            prof.append(pos)
        v, prof = 0.0, prof + [pos] * 40
    truth, j = [], 0
    for d in prof:
        while j < len(s) - 2 and s[j + 1] < d:
            j += 1
        u = (d - s[j]) / (s[j + 1] - s[j])
        lap_part = max(0.0, (d - stop) / (s[-1] - stop))
        truth.append((fine[j][0] + u * (fine[j + 1][0] - fine[j][0]), fine[j][1] + u * (fine[j + 1][1] - fine[j][1]),
                      4 * math.pi * (lap_part - math.sin(2 * math.pi * lap_part) / (2 * math.pi))))   # two full turns, ends at 0
    mid = 20 + next(i for i, d in enumerate(prof[20:]) if d >= stop) + 15

    cols = ("type,seq,t_ns,board_valid,hub_valid,raw_x,raw_y,raw_x2,octo_h,octo_w,hub_yaw,hub_w,board_x,board_y,head_octo,head_hub,head_pod,"
            "board_x_f,board_y_f,board_th,match_x,match_y,match_th,wheel_x,wheel_y,wheel_th,whub_x,whub_y,whub_th,"
            "wvote_x,wvote_y,wvote_th,vote_src,interval_ms,read_ms")
    poses, heads = ("board", "match", "wheel", "whub", "wvote"), ("head_octo", "head_hub", "head_pod")
    err_cols = "type,seq,t_ns,kind,truth_x,truth_y,truth_th," + ",".join(f"err_{p}_{c}" for p in poses for c in ("x", "y", "th")) + "," + ",".join("err_" + h for h in heads)
    out = ["# OdoCompare v2  heading=CW+ rad  units=mm  poses=field frame", "# SYNTHETIC: made by odo_viz.py --demo, not a robot run",
           "# start x=0.0 y=0.0 th=0.0", "# E rows: " + err_cols, cols]
    seq, ns = 0, 10 ** 11
    for lap in (1, 2):
        out.append(f"E,{seq},{ns},reset,0.0,0.0,0.0" + "," * 18)
        P, H, hub_held, src = {p: [0.0, 0.0] for p in poses}, dict.fromkeys(heads, 0.0), 0.0, "o"
        n = len(truth)
        for i in range(n):
            a, b = truth[max(0, i - 1)], truth[i]
            dth, dx, dy = b[2] - a[2], b[0] - a[0], b[1] - a[1]
            moving = math.hypot(dx, dy) > 0.01
            jolt = lap == 2 and 0 <= i - int(n * .55) < 8
            drop = lap == 1 and int(n * .50) <= i < int(n * .60)
            d = {"head_octo": dth * 1.0008 + (math.radians(0.42) if jolt else 0), "head_hub": 0.0, "head_pod": dth * 1.0045}
            if moving:
                d["head_octo"] += rnd.gauss(0, 2e-5); d["head_pod"] += rnd.gauss(3e-6, 2e-4)
            if drop:
                hub_held += dth
            else:
                d["head_hub"], hub_held = (dth + hub_held) * 1.0025 + (rnd.gauss(4e-6, 5e-5) if moving else 0), 0.0
            src = "h" if lap == 2 and 0 <= i - int(n * .55) - 1 < 28 else "o"
            c, k = math.cos(a[2]), math.sin(a[2])
            bx, by = (dx * c + dy * k) * 1.003, (-dx * k + dy * c) * 1.0015   # shared pod scale error
            if moving:
                bx, by = bx + rnd.gauss(0, .25), by + rnd.gauss(0, .25)
            use = {"board": "head_octo", "match": "head_hub", "wheel": "head_pod", "whub": "head_hub", "wvote": {"o": "head_octo", "h": "head_hub"}[src]}
            for p in poses:
                own = P[p] + [0.0] if len(P[p]) == 2 else P[p]
                h = own[2] + d[use[p]] / 2
                P[p] = [own[0] + bx * math.cos(h) - by * math.sin(h), own[1] + bx * math.sin(h) + by * math.cos(h), own[2] + d[use[p]]]
            for h in heads:
                H[h] += d[h]
            seq, ns = seq + 1, ns + int(dt * 1e9)
            pose = ",".join(f"{P[p][0]:.3f},{P[p][1]:.3f},{P[p][2]:.6f}" for p in poses)
            yaw = "NaN" if drop else f"{-H['head_hub']:.6f}"
            out.append(f"T,{seq},{ns},1,{0 if drop else 1},0,0,0,{H['head_octo']:.6f},0.0,{yaw},0.0,{P['board'][0]:.3f},{P['board'][1]:.3f},"
                       f"{H['head_octo']:.6f},{H['head_hub']:.6f},{H['head_pod']:.6f},{pose},{src},25.0,7.0")
            for kind, when, tr in (("CHECK", mid, (2438.0, 0.0, None)), ("TRIAL", n - 1, (0.0, 0.0, 0.0))):
                if i == when:
                    wrap = lambda q: "NaN" if tr[2] is None else f"{math.remainder(q, 2 * math.pi):.6f}"
                    out.append(f"E,{seq},{ns},{kind},{tr[0]},{tr[1]},{'NaN' if tr[2] is None else tr[2]},"
                               + ",".join(f"{P[p][0] - tr[0]:.3f},{P[p][1] - tr[1]:.3f},{wrap(P[p][2])}" for p in poses) + "," + ",".join(wrap(H[h]) for h in heads))
    path.write_text("\n".join(out) + "\n")
    return path


def selftest():
    with tempfile.TemporaryDirectory() as d:
        p = synth(Path(d) / "OdoCompare_demo.csv")
        data = build(p)
        a, b = data["laps"]
        assert data["sim"] and data["scored"] == 2
        # the score is the last logged pose minus the mark, through both the E row and the placed path
        for l in (a, b):
            for k in NAME:
                x, y, _ = l["pose"][k][-1]
                assert abs(math.hypot(x - l["mark"][0], y - l["mark"][1]) - l["end"][k]["mm"]) < 0.1
            assert abs(l["check"]["mm"] - 2438) < 0.1
        assert a["deadSec"] > 1 and not a["switched"] and "fair test" in a["notes"]
        assert b["deadSec"] == 0 and len(b["switched"]) == 1
        # Blue is the same field turned 180 degrees; an explicit start moves and turns the path
        q = build(p, blue=True)["laps"][0]["pose"]["octo"][50]
        assert abs(q[0] + a["pose"]["octo"][50][0] - FIELD) < 1e-3 and abs(q[1] + a["pose"]["octo"][50][1] - FIELD) < 1e-3
        c = build(p, start=(1000, 500, 90))["laps"][0]["check"]["at"]
        assert abs(c[0] - 1000) < 1e-6 and abs(c[1] - 2938) < 1e-6
        # ties are not called as wins, and a lap without A is not scored unless --parked
        l = dict(b, end={k: {"mm": m} for k, m in zip(NAME, (20, 90, 14))})
        assert verdict(l)[0].startswith("Wheel + heading vote and OctoQuad tied")
        p.write_text("".join(x for x in p.open() if ",TRIAL," not in x)[:-40])   # also cuts the last line short
        assert [l["end"] for l in build(p)["laps"]] == [None, None]
        assert build(p, parked=True)["scored"] == 2
        # A pressed too early, then a real lap: the drive after it is still found
        early = synth(p).read_text().splitlines()
        trial = next(x for x in early if ",TRIAL," in x)
        early = [x for x in early if ",TRIAL," not in x]
        early.insert(30, trial)
        p.write_text("\n".join(early))
        assert len(build(p)["laps"]) == 2
        # v1 logs a failed hub read as exactly 0
        rows = [{"hub_valid": "1", "hub_yaw": y, "head_octo": "0.5"} for y in ["0.3"] + ["0.0"] * 8 + ["0.4"]]
        assert hub_dead(rows) == [False] + [True] * 8 + [False]
        rows = [{"hub_valid": "1", "hub_yaw": y, "head_octo": "0.5"} for y in ["0.3"] + ["-2.9"] * 8 + ["0.0"] * 8]
        assert hub_dead(rows) == [False] + [True] * 16
    print("selftest passed")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", type=Path)
    ap.add_argument("--start", type=lambda s: tuple(float(v) for v in s.split(",")))
    for f in ("--blue", "--parked", "--demo", "--selftest", "--no-open"):
        ap.add_argument(f, action="store_true")
    o = ap.parse_args()
    if o.selftest:
        return selftest()
    if o.start and len(o.start) != 3:
        ap.error("--start needs X,Y,DEG, for example --start 584,584,0")
    if o.demo:
        (LOGS / "demo").mkdir(parents=True, exist_ok=True)
        src = synth(LOGS / "demo" / "demo_run.csv")   # not OdoCompare_*, so it is never picked as the newest run
    else:
        src = o.csv or max(LOGS.rglob("OdoCompare_*.csv"), key=lambda p: p.name, default=None)
        if src is None:
            sys.exit(f"no OdoCompare_*.csv under {LOGS}")
    data = build(src, o.start, o.blue, o.parked)
    out = src.with_suffix(".html")
    write(data, out)
    print(f"{src}")
    for i, l in enumerate(data["laps"], 1):
        print(f"  lap {i}: {l['head_line']}. {l['notes']}")
    if data["placed"]:
        print("  start mark assumed at the first tile corner; use --start X,Y,DEG if it was elsewhere")
    if data["outside"]:
        print(f"  WARNING: the OctoQuad path leaves the field, so --start is probably wrong")
    print(f"  page {out}\n  image {out.with_suffix('.png')}")
    if not o.no_open:
        subprocess.run(["open", str(out)])


if __name__ == "__main__":
    main()
