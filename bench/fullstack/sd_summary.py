"""Per-apartment summary of a GitHub Actions run in the worlds/sd suite (tools/gh_exp_fetch.sh layout).

Run from the kit root: python3 bench/fullstack/sd_summary.py SUB [name1,name2]
results/fullstack/SUB/<inst>/<label>/run*/ with labels a<id8>_<r|n>. Per world and arm: coverage, sim time to 90 %,
efficiency at 90 % and final, why the run ended, bumper contact s (all, and the three kinds of piece touched most,
from the world's model names), escapes and waypoints given up (bench/fullstack/m20_lattice_ab.py:trace_stats).
"""
import collections
import glob
import json
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from m20_lattice_ab import trace_stats  # noqa: E402


def contact_kinds(trace):
    t0, per = None, collections.defaultdict(set)
    try:
        for line in open(trace):
            r = json.loads(line)
            if r[0] == 'log' and t0 is None and r[3].endswith('coverage_planner') and 'coverage plan:' in r[5]:
                t0 = r[2]
            elif r[0] == 'bump' and t0 is not None and r[2] >= t0:
                for n in r[4]:
                    kind = re.sub(r'_\d+$', '', n.split('::')[0])
                    per[kind].add(int(r[2] * 10))
    except OSError:
        return {}
    return {k: len(v) / 10 for k, v in per.items()}


def main():
    sub = sys.argv[1]
    names = dict(zip((str(i) for i in range(1, 10)), sys.argv[2].split(','))) if len(sys.argv) > 2 else {}
    labels = sorted({os.path.basename(d) for d in glob.glob(f'results/fullstack/{sub}/*/*')})
    print(f'{"world":14s} {"arm":8s} {"cov":>6s} {"t90":>6s} {"eff90":>6s} {"final":>6s} {"end":16s} {"contact":>7s} '
          f'{"esc":>3s} {"skip":>4s}  touched most (s)')
    for lab in labels:
        for d in sorted(glob.glob(f'results/fullstack/{sub}/*/{lab}/run*')):
            inst = d.split('/')[-3]
            try:
                r = json.load(open(d + '/report.json'))
            except (OSError, ValueError):
                print(f'{lab:14s} {names.get(inst, inst):8s} no report ({open(d + "/rc").read().strip() if os.path.exists(d + "/rc") else "?"})')
                continue
            ts = trace_stats(d + '/trace.jsonl') or {}
            kinds = sorted(contact_kinds(d + '/trace.jsonl').items(), key=lambda kv: -kv[1])[:3]
            t90 = r.get('time_to_target_s')
            e90 = r.get('efficiency_at_target')
            print(f'{lab:14s} {names.get(inst, inst):8s} {r.get("coverage", 0):6.3f} '
                  f'{t90 if t90 is not None else float("nan"):6.0f} {e90 if e90 is not None else float("nan"):6.3f} '
                  f'{r.get("efficiency_final") or float("nan"):6.3f} {str(r.get("end_reason"))[:16]:16s} '
                  f'{ts.get("contact", float("nan")):7.1f} {ts.get("esc", -1):3d} {ts.get("skip", -1):4d}  '
                  + ', '.join(f'{k} {v:.0f}' for k, v in kinds))


if __name__ == '__main__':
    main()
