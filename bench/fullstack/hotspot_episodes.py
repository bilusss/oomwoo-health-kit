"""Contact episodes inside one floor box, with the coverage_planner log lines around each (M22 diagnosis).

Run from the kit root: python3 bench/fullstack/hotspot_episodes.py SUB INST LABEL X0 X1 Y0 Y1 [RUN_GLOB]
An episode is a run of bump rows (ground-truth pose inside the box) with gaps under 2 s sim time.
"""
import glob
import json
import sys


def main():
    sub, inst, label = sys.argv[1:4]
    x0, x1, y0, y1 = map(float, sys.argv[4:8])
    rg = sys.argv[8] if len(sys.argv) > 8 else 'run*'
    for f in sorted(glob.glob(f'results/fullstack/{sub}/{inst}/{label}/{rg}/trace.jsonl')):
        rows = [json.loads(line) for line in open(f)]
        gt = None
        eps, cur = [], None
        logs = [(r[2], r[5]) for r in rows if r[0] == 'log' and r[3].endswith('coverage_planner')]
        for r in rows:
            if r[0] == 'gt':
                gt = (r[3], r[4], r[5])
            elif r[0] == 'bump' and gt and x0 <= gt[0] <= x1 and y0 <= gt[1] <= y1:
                objs = sorted(set(n.split('::')[0] for n in r[4]))
                if cur and r[2] - cur['t1'] < 2.0:
                    cur['t1'] = r[2]
                    cur['objs'].update(objs)
                    cur['sides'].add(r[3])
                    cur['n'] += 1
                else:
                    cur = {'t0': r[2], 't1': r[2], 'objs': set(objs), 'sides': {r[3]}, 'n': 1,
                           'pose': gt}
                    eps.append(cur)
        tot = sum(e['t1'] - e['t0'] + 0.1 for e in eps)
        print(f'== {f}: {len(eps)} episodes, ~{tot:.1f} s')
        for e in eps:
            if e['t1'] - e['t0'] < 1.0:
                continue
            x, y, yaw = e['pose']
            print(f"  t={e['t0']:.1f}-{e['t1']:.1f} ({e['t1'] - e['t0']:.1f} s) at ({x:.2f},{y:.2f}) yaw {yaw:+.2f}"
                  f" sides {''.join(sorted(e['sides']))} objs {', '.join(sorted(e['objs']))}")
            for t, m in logs:
                if e['t0'] - 6 <= t <= e['t1'] + 3:
                    print(f'      {t:8.1f} {m[:150]}')


if __name__ == '__main__':
    main()
