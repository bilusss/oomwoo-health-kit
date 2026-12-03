#!/usr/bin/env python3
"""How runs end after the escape budget is spent (coverage_planner: "escape budget spent ... no more reverses").

    python3 bench/fullstack/budget_end.py RUN_DIR...

Per run: sim time the budget ran out (first "escape budget spent" line), coverage then (last "coverage X%" line before
it) and at the end, the end reason, and whether the rest of the run was spent wedged (from then on only "stuck (no
progress)" skips and no coverage gain). Totals at the bottom.
"""
import json
import os
import re
import sys


def main():
    n = spent = wedged_after = 0
    lost = []
    print(f'{"run":44s} {"spent at":>8s} {"cov then":>8s} {"cov end":>7s} {"end":>14s} {"stuck skips after":>17s}')
    for d in sys.argv[1:]:
        p = os.path.join(d, 'trace.jsonl')
        if not os.path.exists(p):
            continue
        rep = json.load(open(os.path.join(d, 'report.json'))) if os.path.exists(os.path.join(d, 'report.json')) else {}
        n += 1
        t_spent = None
        cov_then = cov_last = 0.0
        stuck_after = 0
        for line in open(p):
            r = json.loads(line)
            if r[0] != 'log' or not r[3].endswith('coverage_planner'):
                continue
            m = re.search(r'coverage ([\d.]+)%', r[5])
            if m:
                cov_last = float(m.group(1)) / 100
            if 'escape budget spent' in r[5] and t_spent is None:
                t_spent, cov_then = r[2], cov_last
            if t_spent is not None and 'stuck (no progress)' in r[5]:
                stuck_after += 1
        tag = '/'.join(d.rstrip('/').split('/')[-4:-1])
        cov_end = rep.get('coverage', 0.0)
        if t_spent is not None:
            spent += 1
            if stuck_after >= 10:
                wedged_after += 1
                lost.append(cov_end)
        print(f'{tag:44s} {'-' if t_spent is None else str(round(t_spent)):>8} {cov_then:8.3f} {cov_end:7.3f} '
              f'{rep.get("end_reason", "?"):>14s} {stuck_after:17d}')
    print(f'\n{n} runs; budget spent in {spent}; of those {wedged_after} then skipped 10+ waypoints as "stuck" '
          f'(final coverage median {sorted(lost)[len(lost) // 2] if lost else float("nan"):.3f})')


if __name__ == '__main__':
    main()
