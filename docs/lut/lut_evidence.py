#!/usr/bin/env python3
"""Made / shot per distance, RPS and hood, from every ShotLog_*.csv under robot-logs/. Only marked shots count.

  python3 docs/lut/lut_evidence.py            # marked shots, grouped
  python3 docs/lut/lut_evidence.py --pull     # first copy ShotLogs this laptop does not have yet from the robot
"""
import csv, subprocess, sys
from pathlib import Path

LOGS = Path(__file__).resolve().parents[2] / "robot-logs"
ROBOT = "/sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs/"
FIRST = "2026_12_24__15"          # flywheel weights went on before this; older shots are a different wheel
NEW_HOOD = "2026_12_25__18"       # hood range became 0.23..0.34 (was 0.14..0.264)
HOOD_LOG_OK = "2026_12_26__16_44"  # before this the servo stopped at 0.264 while the log kept the requested value
BALLS = 4                         # ponytail: BallsLoaded always logs 0, so every volley is assumed to be 4 balls


def rescale(old):
    """Old hood scale to the new one. Linear guess (same formula as the config's 2026-12-26 rescale), not measured."""
    return 0.23 + (old - 0.14) * (0.34 - 0.23) / (0.264 - 0.14)


def pull():
    have = {p.name for p in LOGS.rglob("ShotLog_*.csv")}
    names = subprocess.run(["adb", "shell", "ls", ROBOT], capture_output=True, text=True, check=True).stdout.split()
    new = [n for n in names if n.startswith("ShotLog_") and n not in have and n[8:] >= FIRST]
    if new:
        out = LOGS / ("pull-lut-" + max(new)[8:28])
        out.mkdir(exist_ok=True)
        for n in new:
            subprocess.run(["adb", "pull", ROBOT + n, str(out)], check=True, capture_output=True)
    print(f"pulled {len(new)} new ShotLogs")


def main():
    files = {}
    for p in LOGS.rglob("ShotLog_*.csv"):  # the same log can sit in two pulls: keep the longer copy
        if p.name[8:] >= FIRST and (p.name not in files or p.stat().st_size > files[p.name].stat().st_size):
            files[p.name] = p
    groups, total, marked = {}, 0, 0
    for name, path in sorted(files.items()):
        stamp = name[8:28]
        with open(path, newline="") as f:
            shots = {r["n"]: r for r in csv.DictReader(f)}  # last line per shot has its final marks
        for r in shots.values():
            total += 1
            made = int(r["Made"])
            if made < 0:
                continue
            marked += 1
            hood = float(r["HoodPosition"])
            if stamp < NEW_HOOD:
                scale, hood = "old", rescale(hood)
            else:
                scale = "new" if stamp >= HOOD_LOG_OK else "BAD"
            key = (scale, round(float(r["DistanceToTargetMM"]) / 20) * 20, round(float(r["TargetRPS"]), 1), round(hood, 3))
            groups.setdefault(key, []).append((made, float(r["CurrentRPS"]), stamp[5:17]))
    print(f"{len(files)} logs, {total} shots, {marked} marked\n")
    print("scale  ~mm   target  hood(new)  made/shot  real RPS at release  when")
    for (scale, mm, rps, hood), v in sorted(groups.items(), key=lambda g: (g[0][1], g[0][0], g[0][2])):
        real = [x[1] for x in v]
        print(f"{scale:5} {mm:5} {rps:7.1f} {hood:9.3f}  {sum(x[0] for x in v):4}/{BALLS * len(v):<4} "
              f"{min(real):9.2f}..{max(real):.2f}       {v[0][2]}")


if __name__ == "__main__":
    assert abs(rescale(0.14) - 0.23) < 1e-9 and abs(rescale(0.264) - 0.34) < 1e-9
    if "--pull" in sys.argv:
        pull()
    main()
