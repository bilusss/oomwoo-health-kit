"""Where the robot touches furniture, per build: bumper contact time binned by 0.5 m floor cell and by object.

Run from the kit root: python3 bench/fullstack/contact_map.py SUB LABEL   (e.g. m21 lr_reactive)
results/fullstack/SUB/1 vs SUB/2 (m20/m21: 1 = pass lattice, 2 = jazzy). Contact time counts 0.1 s sim-time bins with
at least one bump row after the coverage plan was logged; the floor cell is the ground-truth pose of the robot then.
Trace bump rows are ['bump', wall, sim_t, side, [collision names], x, y, z].
"""
import collections
import glob
import json
import sys


def runs(sub, inst, label):
    for f in sorted(glob.glob(f'results/fullstack/{sub}/{inst}/{label}/run*/trace.jsonl')):
        t0, gt, cells, objs = None, None, collections.Counter(), collections.Counter()
        seen = set()
        for line in open(f):
            r = json.loads(line)
            if r[0] == 'log' and t0 is None and r[3].endswith('coverage_planner') and 'coverage plan:' in r[5]:
                t0 = r[2]
            elif r[0] == 'gt':
                gt = (r[3], r[4])
            elif r[0] == 'bump' and t0 is not None and r[2] >= t0 and gt:
                k = int(r[2] * 10)
                if k in seen:
                    continue
                seen.add(k)
                cells[(round(gt[0] * 2) / 2, round(gt[1] * 2) / 2)] += 0.1
                for c in set(n.split('::')[0] for n in r[4]):
                    objs[c] += 0.1
        yield f, cells, objs


def main():
    sub, label = sys.argv[1], sys.argv[2]
    names = sys.argv[3].split(',') if len(sys.argv) > 3 else ['lattice', 'jazzy']
    for inst, name in (('1', names[0]), ('2', names[1])):
        cells, objs, n = collections.Counter(), collections.Counter(), 0
        for _, c, o in runs(sub, inst, label):
            cells += c
            objs += o
            n += 1
        if not n:
            continue
        print(f'{name} ({n} runs), contact s per run')
        print('  by 0.5 m cell:', ', '.join(f'({x:+.1f},{y:+.1f}) {v / n:.1f}' for (x, y), v in cells.most_common(8)))
        print('  by object:    ', ', '.join(f'{k} {v / n:.1f}' for k, v in objs.most_common(8)))


if __name__ == '__main__':
    main()
