"""Share of bumper contact time at a spot the robot already touched earlier in the same run (M22).

Run from the kit root: python3 bench/fullstack/repeat_contacts.py SUB LABEL [R] [GAP_S]
A 0.1 s contact bin is a repeat when the contact point (ground-truth pose pushed 0.175 m along the heading) lies within
R m (default 0.25) of a contact point recorded more than GAP_S s (default 5) earlier. This is the contact time a tactile
obstacle layer could at most save within one run (it learns only from earlier contacts).
"""
import glob
import json
import math
import sys


def run_stats(path, rad, gap):
    gt, t0 = None, None
    pts, seen = [], set()
    tot = rep = 0.0
    for line in open(path):
        r = json.loads(line)
        if r[0] == 'log' and t0 is None and r[3].endswith('coverage_planner') and 'coverage plan:' in r[5]:
            t0 = r[2]
        elif r[0] == 'gt':
            gt = (r[3], r[4], r[5])
        elif r[0] == 'bump' and t0 is not None and r[2] >= t0 and gt:
            k = int(r[2] * 10)
            if k in seen:
                continue
            seen.add(k)
            cx, cy = gt[0] + 0.175 * math.cos(gt[2]), gt[1] + 0.175 * math.sin(gt[2])
            tot += 0.1
            if any(t < r[2] - gap and (cx - x) ** 2 + (cy - y) ** 2 < rad * rad for t, x, y in pts):
                rep += 0.1
            pts.append((r[2], cx, cy))
    return tot, rep


def main():
    sub, label = sys.argv[1], sys.argv[2]
    rad = float(sys.argv[3]) if len(sys.argv) > 3 else 0.25
    gap = float(sys.argv[4]) if len(sys.argv) > 4 else 5.0
    for inst in sorted(glob.glob(f'results/fullstack/{sub}/*/')):
        rows = [run_stats(f, rad, gap) for f in sorted(glob.glob(f'{inst}{label}/run*/trace.jsonl'))]
        if not rows:
            continue
        tot = sum(t for t, _ in rows) / len(rows)
        rep = sum(r for _, r in rows) / len(rows)
        print(f'{inst} {label}: {len(rows)} runs, contact {tot:.1f} s/run, of it repeat {rep:.1f} s ({rep / max(tot, 1e-9):.0%})')


if __name__ == '__main__':
    main()
