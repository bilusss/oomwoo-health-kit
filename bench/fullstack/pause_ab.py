"""Runs with and without interruptions (tools/pause_probe.py), scored without what was driven while paused.

Run from the kit root: uv run --no-project --with numpy python bench/fullstack/pause_ab.py SUB [name1,name2]
The coverage_meter counts every move, the trip to the dock included; here the floor and the path of the paused stretches
("job control: pausing" ... "job control: resuming" in the planner's log, "paused" and "resumed" up to job1) are left out, for both arms alike. Per run: the
meter's coverage, coverage without the pauses, path and time to 90 % (paused time left out), then each interruption.
"""
import glob
import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from miss_runs import dilate4, flood4, read_map  # noqa: E402

MAPS = os.path.expanduser('~/projects/oomwoo-ros2-tools/src/oomwoo_sim_support/maps')
_masks = {}


def world(label):
    m = re.match(r'a([0-9a-f]{8})_', label)
    if m:
        return f'worlds/sd/sd_{m[1]}/sd_{m[1]}.yaml'
    return f'{MAPS}/{"living_room" if label.startswith("lr") else "test_room"}.yaml'


def score(trace, yaml):
    free, res, origin = _masks.setdefault(yaml, read_map(yaml))
    t0, paused, gts, spans = None, None, [], []
    for line in open(trace):
        r = json.loads(line)
        if r[0] == 'gt':
            gts.append(r)
        elif r[0] == 'log' and r[3].endswith('coverage_planner'):
            if 'coverage plan:' in r[5]:
                t0 = r[2]
            elif 'job control: paus' in r[5]:
                paused = r[2]
            elif 'job control: resum' in r[5] and paused is not None:
                spans.append((paused, r[2]))
                paused = None
    if t0 is None or not gts:
        return None
    start = (int((gts[0][4] - origin[1]) / res), int((gts[0][3] - origin[0]) / res))
    reach = flood4(free, start)
    clean = dilate4(reach & ~dilate4(~free, 3), 4) & reach & ~dilate4(~free, 3)
    cov = np.zeros_like(free)
    yy, xx = np.mgrid[-4:5, -4:5]
    disk = yy ** 2 + xx ** 2 <= 16
    prev, path, idle, t90 = None, 0.0, 0.0, None
    for r in gts:
        t = r[2]
        if t < t0:
            continue
        if any(a <= t <= b for a, b in spans):
            prev = None
            continue
        p = np.array([r[3], r[4]])
        d = 0.0 if prev is None else float(np.linalg.norm(p - prev))
        n = max(1, int(d / 0.05))
        for k in range(1, n + 1):
            q = p if prev is None else prev + (p - prev) * k / n
            x, y = int((q[0] - origin[0]) / res), int((q[1] - origin[1]) / res)
            if 4 <= x < free.shape[1] - 4 and 4 <= y < free.shape[0] - 4:
                cov[y - 4:y + 5, x - 4:x + 5] |= disk
        path += d
        prev = p
        if t90 is None and (cov & clean).sum() >= 0.9 * clean.sum():
            t90 = t - t0 - sum(min(b, t) - a for a, b in spans if a < t)
    return dict(cov=float((cov & clean).sum() / clean.sum()), path=path, t90=t90, pauses=len(spans),
                paused_s=sum(b - a for a, b in spans))


def main():
    sub = sys.argv[1]
    names = dict(zip('123456789', sys.argv[2].split(','))) if len(sys.argv) > 2 else {}
    print(f'{"label":14s} {"arm":10s} {"meter":>6s} {"clean":>6s} {"t90":>5s} {"path m":>6s} {"end":15s} pauses')
    for d in sorted(glob.glob(f'results/fullstack/{sub}/*/*/run*'), key=lambda d: (d.split('/')[-2], d)):
        inst, label = d.split('/')[-3:-1]
        if not os.path.exists(d + '/report.json'):
            print(f'{label:14s} {names.get(inst, inst):10s} no report')
            continue
        rep = json.load(open(d + '/report.json'))
        s = score(d + '/trace.jsonl', world(label))
        rows = [json.loads(line) for line in open(d + '/pauses.jsonl')] if os.path.exists(d + '/pauses.jsonl') else []
        what = '; '.join(f'{r["at"]:.0%} stop {r["stop_s"]:.1f} s {r["stop_m"] * 100:.0f} cm drift {r["drift_m"] * 100:.0f} cm'
                         + (f' dock {r["dock"]} ({r["dock_m"]} m)' if 'dock' in r else '')
                         + ('' if r['move_s'] else ' NOT MOVING') for r in rows)
        print(f'{label:14s} {names.get(inst, inst):10s} {rep["coverage"]:6.3f} {s["cov"]:6.3f} '
              f'{s["t90"] if s["t90"] else float("nan"):5.0f} {s["path"]:6.1f} {rep["end_reason"][:15]:15s} {what}')


if __name__ == '__main__':
    main()
