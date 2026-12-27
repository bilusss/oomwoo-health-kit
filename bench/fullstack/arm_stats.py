#!/usr/bin/env python3
"""Per-arm totals and p-values from a sd_summary.py table, for the apartments and living_room separately.

    python3 bench/fullstack/sd_summary.py esc3 stock,win,e100,tac,tacwin,tac100 > s.txt
    uv run --no-project --with scipy python bench/fullstack/arm_stats.py s.txt [REFERENCE]

p against the reference arm ('stock' if there is one, else the first in the table): Fisher exact for "reached 90 %",
and a permutation test on the mean coverage that shuffles the arms within a world (runs of one flat are alike).
"""
import random
import statistics as st
import sys
from collections import defaultdict

from scipy.stats import fisher_exact

COLS = ('world', 'arm', 'cov', 't90', 'eff90', 'final', 'end', 'contact', 'esc', 'skip')
GROUPS = {'apartments, reactive': lambda w: w[0] == 'a' and w.endswith('_r'),
          'apartments, nav2': lambda w: w[0] == 'a' and w.endswith('_n'),
          'apartments, both': lambda w: w[0] == 'a',
          'living_room, reactive': lambda w: w == 'lr_reactive',
          'living_room, nav2': lambda w: w == 'lr_nav2'}


def read(path):
    runs = []
    for line in open(path):
        parts = line.split()
        if len(parts) < len(COLS) or parts[0] == 'world' or 'report' in parts:
            continue
        run = dict(zip(COLS, parts))
        for k in COLS[2:6] + COLS[7:]:
            run[k] = float(run[k])
        runs.append(run)
    return runs


def perm_p(a, b, n=20000):
    """Two-sided p for the difference of the mean coverage; runs change arms only within their own world."""
    def diff(split):
        x = [c for s in split.values() for c in s[0]]
        y = [c for s in split.values() for c in s[1]]
        return abs(st.mean(x) - st.mean(y))
    worlds = {}
    for w in {r['world'] for r in a + b}:
        worlds[w] = ([r['cov'] for r in a if r['world'] == w], [r['cov'] for r in b if r['world'] == w])
    seen, hits = diff(worlds), 0
    for _ in range(n):
        split = {}
        for w, (x, y) in worlds.items():
            pool = x + y
            random.shuffle(pool)
            split[w] = (pool[:len(x)], pool[len(x):])
        hits += diff(split) >= seen - 1e-12
    return hits / n


def main():
    random.seed(1)
    runs = read(sys.argv[1])
    arms = list(dict.fromkeys(r['arm'] for r in runs))
    ref = sys.argv[2] if len(sys.argv) > 2 else 'stock' if 'stock' in arms else arms[0]
    arms = [ref] + [a for a in arms if a != ref]
    for name, member in GROUPS.items():
        by = defaultdict(list)
        for r in runs:
            if member(r['world']):
                by[r['arm']].append(r)
        if not by:
            continue
        print(f'== {name}')
        print(f'{"arm":10s} {"n":>3s} {"r90":>6s} {"p_r90":>6s} {"mean":>6s} {"p_mean":>6s} {"median":>6s} {"<0.5":>4s} '
              f'{"plateau":>7s} {"contact":>7s} {"esc":>5s} {"skip":>5s} {"eff90":>6s} {"final":>6s}')
        base = by[ref]
        for a in arms:
            d = by.get(a)
            if not d:
                continue
            r90 = sum(r['cov'] >= 0.90 for r in d)
            p1 = p2 = float('nan')
            if a != ref and base:
                b90 = sum(r['cov'] >= 0.90 for r in base)
                p1 = fisher_exact([[r90, len(d) - r90], [b90, len(base) - b90]])[1]
                p2 = perm_p(d, base)
            eff = [r['eff90'] for r in d if r['eff90'] == r['eff90']]
            fin = [r['final'] for r in d if r['end'] == 'sweep_complete']
            print(f'{a:10s} {len(d):3d} {r90:3d}/{len(d):<2d} {p1:6.3f} {st.mean(r["cov"] for r in d):6.3f} {p2:6.3f} '
                  f'{st.median(r["cov"] for r in d):6.3f} {sum(r["cov"] < 0.5 for r in d):4d} '
                  f'{sum(r["end"] == "plateau" for r in d):7d} {st.median(r["contact"] for r in d):7.1f} '
                  f'{st.median(r["esc"] for r in d):5.1f} {st.median(r["skip"] for r in d):5.1f} '
                  f'{st.median(eff) if eff else float("nan"):6.3f} {st.median(fin) if fin else float("nan"):6.3f}')
    flats = sorted({r['world'] for r in runs if r['world'][0] == 'a'})
    if flats:
        print('== coverage per flat (runs)')
        for w in flats:
            print(f'{w:14s} ' + '  '.join(
                f'{a}: ' + ' '.join(f'{r["cov"]:.3f}' for r in runs if r['world'] == w and r['arm'] == a) for a in arms))


if __name__ == '__main__':
    main()
