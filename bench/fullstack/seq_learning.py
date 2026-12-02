"""M24: does a tactile map kept across cleanings pay off? Per run index across sequences, kept vs fresh.

Run from the kit root: python3 bench/fullstack/seq_learning.py SUB LABEL [OBJ_PREFIX]
results/fullstack/SUB/<inst>/<LABEL>_seq<j>/run<k>/ (tools/gh_exp_fetch.sh layout; inst 1 = map kept across the
sequence, 2 = every run starts empty). Per k: runs, mean coverage, reached 90 %, mean sim time to 90 %, mean bumper
contact s (all, and on objects whose name starts with OBJ_PREFIX, default low_box), contacts in the kept map file after
the run.
"""
import glob
import json
import re
import statistics as st
import sys


def contact(trace, prefix):
    t0, allb, objb = None, set(), set()
    for line in open(trace):
        r = json.loads(line)
        if r[0] == 'log' and t0 is None and r[3].endswith('coverage_planner') and 'coverage plan:' in r[5]:
            t0 = r[2]
        elif r[0] == 'bump' and t0 is not None and r[2] >= t0:
            k = int(r[2] * 10)
            allb.add(k)
            if any(n.split('::')[0].startswith(prefix) for n in r[4]):
                objb.add(k)
    return len(allb) / 10, len(objb) / 10


def main():
    sub, label = sys.argv[1], sys.argv[2]
    prefix = sys.argv[3] if len(sys.argv) > 3 else 'low_box'
    for inst, name in (('1', 'kept'), ('2', 'fresh')):
        rows = {}
        for d in glob.glob(f'results/fullstack/{sub}/{inst}/{label}_seq*/run*'):
            k = int(re.search(r'run(\d+)$', d).group(1))
            try:
                rep = json.load(open(d + '/report.json'))
            except (OSError, ValueError):
                continue
            if not rep.get('measurement_valid', True) or (rep.get('coverage') or 0) < 0.1:
                continue
            c_all, c_obj = contact(d + '/trace.jsonl', prefix)
            try:
                kept = len(json.load(open(d + '/tactile_after.json'))['contacts'])
            except (OSError, ValueError, KeyError):
                kept = None
            rows.setdefault(k, []).append((rep['coverage'], rep.get('target_crossed'), rep.get('time_to_target_s'),
                                           c_all, c_obj, kept))
        print(f'{name}: run  n  coverage  r90  t90 mean  contact all  on {prefix}  map contacts')
        for k in sorted(rows):
            v = rows[k]
            t90 = [x[2] for x in v if x[2] is not None]
            kept = [x[5] for x in v if x[5] is not None]
            print(f'      {k:3d} {len(v):2d}  {st.mean(x[0] for x in v):.3f}   {sum(bool(x[1]) for x in v)}/{len(v)}'
                  f'  {st.mean(t90) if t90 else float("nan"):7.0f}  {st.mean(x[3] for x in v):9.1f}'
                  f'  {st.mean(x[4] for x in v):9.1f}  {st.mean(kept) if kept else float("nan"):8.0f}')


if __name__ == '__main__':
    main()
