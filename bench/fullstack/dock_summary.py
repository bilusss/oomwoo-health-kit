#!/usr/bin/env python3
"""Table of dock cycle runs (tools/dock_probe.py):  python3 dock_summary.py results/fullstack/dock2 [more folders]"""
import json
import pathlib
import statistics as st
import sys

FAILED = ('DOCK_UNREACHABLE', 'DOCK_NOT_FOUND', 'NO_CHARGE', 'DOCK_EXIT_BLOCKED', 'PLANNER_NOT_ANSWERING')
trips, runs = [], []
print(f'{"run":34s} {"end":8s} {"coverage":>8s} {"charges":>7s} {"trips":>5s} {"first try":>9s} '
      f'{"home, s":>8s} {"lateral mm":>10s} {"min":>5s}')
for root in sys.argv[1:]:
    for f in sorted(pathlib.Path(root).rglob('dock.jsonl')):
        rows = [json.loads(line) for line in f.read_text().splitlines()]
        end = rows[-1] if rows and rows[-1].get('summary') else None
        mine, trip = [], None
        for r in rows:
            state, reason = r.get('state'), r.get('reason')
            if state == 'returning' and (trip is None or reason not in FAILED):
                trip = {'why': reason, 't0': r['t'], 'xy': r['pose'][:2], 'fails': []}
            if trip and reason in FAILED and (not trip['fails'] or state in ('returning', 'error')):
                trip['fails'].append(reason)
            if trip and state in ('docked', 'error'):
                trip.update(t1=r['t'], ok=state == 'docked', lateral=abs(r.get('lateral_mm') or 0), yaw=abs(r.get('yaw_deg') or 0))
                mine.append(trip)
                trip = None
        trips += mine
        good = [t for t in mine if t['ok']]
        name = f'{f.parent.parent.name}/{f.parent.name}' if f.parent.name.startswith('run') else f.parent.name
        runs.append((name, end, mine))
        print(f'{name[-34:]:34s} {"home" if end and end["ok"] else rows[-1].get("state") or "?" if rows else "empty":8s} '
              f'{(end or {}).get("coverage") or 0:8.3f} {(end or {}).get("charges") or 0:7d} {len(mine):5d} '
              f'{sum(t["ok"] and not t["fails"] for t in mine):6d}/{len(mine):<2d} '
              f'{st.median([t["t1"] - t["t0"] for t in good]) if good else 0:8.0f} {max([t["lateral"] for t in good], default=0):10.1f} '
              f'{((end or {}).get("seconds") or 0) / 60:5.0f}')
good = [t for t in trips if t['ok']]
print(f'\n{len(runs)} runs, {len(trips)} trips home, {len(good)} ended in the dock, '
      f'{sum(not t["fails"] for t in good)} of them at the first try')
if good:
    s, off = sorted(t['t1'] - t['t0'] for t in good), [t['lateral'] for t in good]
    print(f'time home: median {st.median(s):.0f} s, longest {s[-1]:.0f} s; off centre: median {st.median(off):.1f} mm, '
          f'most {max(off):.1f} mm; angle at most {max(t["yaw"] for t in good):.1f} deg')
for name, end, mine in runs:
    for t in mine:
        if t['fails'] or not t['ok']:
            print(f'  {name}: {t["why"]} at t={t["t0"]:.0f} from ({t["xy"][0]:.2f}, {t["xy"][1]:.2f}): '
                  f'{" ".join(t["fails"])} -> {"docked" if t["ok"] else "gave up"}')
