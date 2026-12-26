"""Score the ball counter against the real number, and measure the motor speed table it needs (BallCountConfig).

python3 score_ball_count.py BeamSysId_*.csv        (BallCountTest_*.csv works too)
Give it a run on a full and one on a weak battery and it also measures SPEED_VOLTAGE_EXPONENT.
Speed: the last 0.5 s of every hold of 1 s or more, so keep holding RT about 1.5 s after a ball went in.
"""
import re
import sys
from collections import defaultdict
from math import log
from statistics import linear_regression, mean

STEADY_MS = 500
MIN_HOLD_MS = 1000
SPEED_VOLTAGE = 12.5  # BallCountConfig
MIN_VOLTAGE_RANGE = 0.7  # between the batteries, to measure the exponent
STALLED_RPS = 2


def value(line, key):
    match = re.search(r'\b' + key + r'=(-?[\d.]+)', line)
    return float(match[1]) if match else None


def read(path):
    """Steps: (name, counted, real). Speeds: (side, real, front RPS, back RPS, volts), side '-' = empty, 'FB' = both."""
    steps, speeds, hold, last_hold, sides, step_name, real = [], [], [], [], set(), '', 0
    for line in open(path):
        if 'event=motor' in line:
            now = value(line, 't')
            if hold and now - hold[-1][0] > 150:
                last_hold, hold = hold, []
            if value(line, 'frontPower') >= 0.95 and value(line, 'backPower') >= 0.95:
                hold.append((now, value(line, 'frontRPS'), value(line, 'backRPS'), value(line, 'volts') or 0))
        elif 'event=trial' in line and value(line, 'accepted') == 1:
            sides |= ({'F'} if value(line, 'front') else set()) | ({'B'} if value(line, 'back') else set())
            step_name = f"front {value(line, 'front'):.0f} back {value(line, 'back'):.0f} out {value(line, 'out'):.0f}"
        elif line.startswith('t='):
            if 'BallCountTest' in path:
                mask = int(value(line, 'm'))
                sides |= ({'F'} if mask & 3 and value(line, 'f') > 0 else set()) | ({'B'} if mask & 12 and value(line, 'b') > 0 else set())
        elif 'event=count' in line or 'event=real' in line:
            before, real = real, int(value(line, 'real'))
            counted = value(line, 'counted') if 'event=count' in line else value(line, 'combined')
            if counted is not None and (before or real):
                steps.append((step_name, int(counted), real))
            samples = hold or last_hold
            if real >= before and samples and samples[-1][0] - samples[0][0] >= MIN_HOLD_MS:
                steady = [s for s in samples if s[0] > samples[-1][0] - STEADY_MS]
                side = ''.join(sorted(sides, reverse=True)) if real else '-'
                speeds.append((side, real, *(mean(s[i] for s in steady) for i in (1, 2, 3))))
            hold, last_hold = [], []
            if real == 0:
                sides = set()
    return steps, speeds


def main(paths):
    steps, speeds = [], []
    for path in paths:
        a, b = read(path)
        steps += a
        speeds += b
    if steps:
        print(f'COUNTER RIGHT: {sum(c == r for _, c, r in steps)} of {len(steps)}')
        for name, counted, real in steps:
            if counted != real:
                print(f'  wrong: said {counted}, really {real}  ({name})')
    print('\nSTEADY SPEED PER HOLD')
    for side, real, front, back, volts in sorted(speeds):
        print(f'  {side:2} {real} balls  front {front:5.1f}  back {back:5.1f} RPS' + (f'  {volts:.1f} V' if volts else ''))
    empty = [s for s in speeds if s[1] == 0]
    if not empty:
        print('\nNo hold with an empty robot: no table')
        return
    exponent = 1
    volts = [s[4] for s in empty]
    if not all(s[4] for s in speeds):
        print('\nNo voltage in some of these logs: read as SPEED_VOLTAGE')
    elif max(volts) - min(volts) >= MIN_VOLTAGE_RANGE:
        exponent = mean(linear_regression([log(v) for v in volts], [log(s[i]) for s in empty]).slope for i in (2, 3))
        print(f'\nSPEED_VOLTAGE_EXPONENT = {exponent:.2f};  ({min(volts):.1f} to {max(volts):.1f} V)')
    else:
        print(f'\nSPEED_VOLTAGE_EXPONENT: needs empty holds {MIN_VOLTAGE_RANGE} V apart, has {min(volts):.1f} to {max(volts):.1f} V. Using 1')

    def scale(volts):
        return (SPEED_VOLTAGE / volts) ** exponent if volts else 1

    empty_front, empty_back = (mean(s[i] * scale(s[4]) for s in empty) for i in (2, 3))
    print(f'EMPTY_FRONT_RPS = {empty_front:.1f};  EMPTY_BACK_RPS = {empty_back:.1f};')
    print('SPEED_DROPS, one {front, back} pair per count and side (F front, B back, FB both). Add new ones, keep the old days:')
    drops = defaultdict(list)
    for side, real, front, back, volts in speeds:
        if real:
            drops[min(3, real), side].append([99 if rps < STALLED_RPS else at_12_5 / scale(volts) - rps
                                              for rps, at_12_5 in ((front, empty_front), (back, empty_back))])
    for (real, side), pairs in sorted(drops.items()):
        print(f'  {real} balls {side:2}  {{{mean(p[0] for p in pairs):.1f}, {mean(p[1] for p in pairs):.1f}}}  ({len(pairs)} holds)')


if __name__ == '__main__':
    main(sys.argv[1:])
