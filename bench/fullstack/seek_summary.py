#!/usr/bin/env python3
"""The searches for the dock (tools/seek_probe.py), one line per flat and the ones that did not go straight.

  python3 bench/fullstack/seek_summary.py results/fullstack/seek2
"""
import glob
import json
import os
import statistics as st
import sys

rows = []
for d in sys.argv[1:]:
    for f in sorted(glob.glob(f'{d}/**/seek.jsonl', recursive=True)):
        name = os.path.basename(os.path.dirname(f)).split('-')
        rows += [dict(json.loads(ln), flat=name[2][1:] if len(name) > 2 else name[0]) for ln in open(f)]

print(f'{"flat":10s} searches  docked  first search  search_s median / max   m median / max  dock_s median / max  bumps  lateral max')
for flat in [*dict.fromkeys(r['flat'] for r in rows), 'all']:
    r = [x for x in rows if flat in (x['flat'], 'all')]
    home = [x for x in r if x['end'] == 'docked']
    once = [x for x in home if x['searches'] == 1]
    found = [x for x in r if x['found']]

    def two(key, v, fmt):
        return f'{st.median(x[key] for x in v):{fmt}} / {max(x[key] for x in v):{fmt}}' if v else '-'
    print(f'{flat:10s} {len(r):5d} {len(home):8d} {len(once):10d}     {two("search_s", found, "5.0f"):>20s} {two("search_m", found, "5.1f"):>18s}'
          f' {two("dock_s", home, "5.0f"):>18s} {sum(x["bumps"] for x in r):7d} {max((abs(x["lateral_mm"]) for x in home), default=0):9.1f} mm')
s = sorted(x['search_s'] for x in rows if x['found'])
if s:
    print(f'\nfound: {len(s)} of {len(rows)}; 9 of 10 within {s[int(.9 * (len(s) - 1))]:.0f} s')
print('\nnot straight:')
for x in rows:
    if x['end'] != 'docked' or x['searches'] != 1 or not x['found']:
        print(f'  {x["flat"]} {x["k"]} from ({x["begin"][0]}, {x["begin"][1]}) end {x["end"]} {x["reason"]} found {x["found"]} after {x["search_s"]} s,'
              f' {x["search_m"]} m, then {x["dock_s"]} s, {x["searches"]} searches, {x["bumps"]} bumps, lost seen {x.get("seen", x.get("gave_up"))}')
