#!/usr/bin/env python3
"""The trips of tools/home_from.sh side by side:  python3 bench/dock/home_table.py results/fullstack/home1/old results/fullstack/home1/new"""
import glob
import json
import sys

arms = {}
for d in sys.argv[1:]:
    arms[d.rstrip('/').rsplit('/', 1)[-1]] = {r['label']: r for r in (json.loads(x) for x in open(f'{d}/home.jsonl') if x[0] == '{')}
names = sorted({k for a in arms.values() for k in a}, key=lambda k: int(k.split('.')[0]))
print(f'{"place":14s}' + ''.join(f'{n:>26s}' for n in arms))
back = {d.rstrip('/').rsplit('/', 1)[-1]: d for d in sys.argv[1:]}
for k in names:
    row = f'{k:14s}'
    for n, a in arms.items():
        r = a.get(k)
        if not r:
            row += f'{"-":>26s}'
            continue
        log = open(glob.glob(f'{back[n]}/{k}.log')[0], errors='replace').read()
        row += f'{("docked" if r["ok"] else r.get("end", "?")) + " %4d s, %d out, %d tries" % (r.get("seconds", 0), log.count("-> BACKING"), log.count("DOCK_UNREACHABLE, ") + log.count("DOCK_NOT_FOUND, ")):>26s}'
    print(row)
both = [k for k in names if all(k in a for a in arms.values())]
for n, a in arms.items():
    ok = [a[k]['seconds'] for k in both if a[k]['ok']]
    print(f'{n}: {len(ok)} of {len(both)} docked, {sorted(ok)[len(ok) // 2] if ok else 0} s in the median, {max(ok or [0])} s the longest')
