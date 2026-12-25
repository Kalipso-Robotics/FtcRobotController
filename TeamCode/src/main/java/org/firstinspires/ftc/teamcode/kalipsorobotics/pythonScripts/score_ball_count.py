"""Score every ball counting method in BallCountTest logs against the real number, and refit the current formulas.

python3 score_ball_count.py BallCountTest_*.csv
Needs the real number set with dpad after every ball, and 0.5 s or more of RT after the ball went in.
"""
import re
import sys

import numpy as np

SETTLE_MS = 500  # the end of a hold that counts as steady


def value(line, key):
    match = re.search(r'\b' + key + r'=(-?[\d.]+)', line)
    return float(match[1]) if match else None


def read(path):
    """Checks: (set, real before, real, {method: count}). Holds: (set, sides, balls, front A, back A, volts)."""
    checks, holds, pending, hold = [], [], [], []
    set_name, real, sides, was_reset, last_motor_ms = '-', 0, set(), False, None

    def end_hold():
        if hold and hold[-1][0] - hold[0][0] > 2 * SETTLE_MS:
            steady = [h for h in hold if h[0] > hold[-1][0] - SETTLE_MS]
            volts = [h[3] for h in steady if h[3]]
            pending.append((np.mean([h[1] for h in steady]) / 1000, np.mean([h[2] for h in steady]) / 1000,
                            np.mean(volts) if volts else None, ''.join(sorted(sides))))
        hold.clear()

    lines = [line.strip() for line in open(path)]
    for i, line in enumerate(lines):
        if 'event=motor' in line:
            now = value(line, 't')
            if last_motor_ms is not None and now - last_motor_ms > 150:
                end_hold()
            last_motor_ms = now
            if value(line, 'frontPower') > 0 and value(line, 'backPower') > 0:
                hold.append((now, value(line, 'frontMA'), value(line, 'backMA'), value(line, 'volts')))
            else:
                end_hold()
        elif line.startswith('t='):
            for side, key in (('F', 'f'), ('B', 'b')):
                if value(line, key) == 1 and int(value(line, 'm')) & (3 if side == 'F' else 12):
                    sides.add(side)
        elif 'event=setCount' in line:
            was_reset = True
        elif 'event=set ' in line:
            set_name = line.split('set=')[1]
        elif 'event=real' in line:
            end_hold()
            new_real = int(value(line, 'real'))
            following = next((x for x in lines[i + 1:] if 'event=real' in x or 'event=motor' in x or 'event=setCount' in x), '')
            # Holds before the last one were still at the old number.
            for n, (front, back, volts, came_in) in enumerate(pending):
                is_last = n == len(pending) - 1
                if 'event=real' in following and is_last:
                    continue  # several presses in a row: only the last one says how many were in
                holds.append((set_name, came_in, new_real if is_last and not was_reset else real, front, back, volts))
            if 'event=real' in following and pending:
                pending[:] = pending[-1:]
            else:
                pending.clear()
                if not was_reset:
                    checks.append((set_name, real, new_real, {k: value(line, k) for k in ('count', 'blocks', 'combined')}))
            if was_reset:
                sides = set()
            real, was_reset = new_real, False
    return checks, holds


def fit(points):
    a = np.array([[1, p[3], p[4]] for p in points])
    y = np.array([min(3, p[2]) for p in points], float)
    counts = {n: (y == n).sum() for n in y}
    w = np.sqrt([1 / counts[n] for n in y])  # every ball count weighs the same
    return np.linalg.lstsq(a * w[:, None], y * w, rcond=None)[0]


def predict(coefficients, point):
    return int(np.clip(round(coefficients @ [1, point[3], point[4]]), 0, 3))


def main(paths):
    checks, holds = [], []
    for path in paths:
        c, h = read(path)
        checks += c
        holds += h
    print('COUNT AT EACH DPAD PRESS (right / total)')
    for name in dict.fromkeys(c[0] for c in checks):
        rows = [c for c in checks if c[0] == name]
        cells = []
        for method, label in (('combined', 'combined'), ('blocks', 'blocks'), ('count', 'old')):
            known = [r for r in rows if r[3][method] is not None]
            if known:
                cells.append(f"{label} {sum(r[3][method] == r[2] for r in known)}/{len(known)}")
        print(f"  {name:60} {'   '.join(cells)}")
    print('\nSTEADY CURRENT PER HOLD')
    for h in holds:
        print(f"  {h[1] or '-':3} balls {h[2]}  front {h[3]:5.2f} A  back {h[4]:5.2f} A" + (f"  {h[5]:.1f} V" if h[5] else ''))
    for side, name in (('F', 'FRONT'), ('B', 'BACK')):
        # Empty holds are the same for both sides.
        points = [h for h in holds if h[1] == side or (h[2] == 0 and h[1] == '')]
        if len({min(3, p[2]) for p in points}) < 3:
            print(f'\nCURRENT_FIT_FROM_{name}: not enough data')
            continue
        c = fit(points)
        inside = sum(predict(c, p) == min(3, p[2]) for p in points)
        held_out = sum(predict(fit(points[:i] + points[i + 1:]), p) == min(3, p[2]) for i, p in enumerate(points))
        print(f'\nCURRENT_FIT_FROM_{name} = {{{c[0]:.2f}, {c[1]:.3f}, {c[2]:.3f}}};  right {inside}/{len(points)},'
              f' on holds left out of the fit {held_out}/{len(points)}')


if __name__ == '__main__':
    main(sys.argv[1:])
