#!/usr/bin/env python3
"""Two builds, the same worlds, several batches pooled: runs that reach 90 %, mean coverage and the rest, per world and in total.

  uv run --no-project --with scipy python bench/fullstack/before_after.py results/fullstack/job2/runs.txt results/fullstack/job4/runs.txt

Reads tables of sd_summary.py with the arms "before" and "after". p: Fisher exact for "reached 90 %"; for the means a permutation test
that shuffles the arms within a world and a batch.
"""
import random
import statistics as st
import sys
from collections import defaultdict

from scipy.stats import fisher_exact

COLS = {'coverage': 2, 't90 s': 3, 'efficiency': 5, 'contact s': 7, 'escapes': 8}
runs = defaultdict(lambda: defaultdict(list))       # (batch, world) -> arm -> rows
for path in sys.argv[1:]:
    for line in open(path):
        p = line.split()
        if len(p) > 8 and p[1] in ('before', 'after'):
            runs[path, p[0]][p[1]].append([float(x) if x != 'n/a' else float('nan') for x in (p[i] for i in COLS.values())])


def pooled(arm, worlds, col):
    return [r[col] for (_, w), a in runs.items() if w in worlds for r in a[arm] if r[col] == r[col]]


def p_value(worlds, col, n=20000):
    groups = [([r[col] for r in a['before'] if r[col] == r[col]], [r[col] for r in a['after'] if r[col] == r[col]])
              for (_, w), a in runs.items() if w in worlds]

    def diff(g):
        return st.mean(x for _, b in g for x in b) - st.mean(x for a, _ in g for x in a)
    d, rnd, hits = diff(groups), random.Random(1), 0
    for _ in range(n):
        g = []
        for a, b in groups:
            x = a + b
            rnd.shuffle(x)
            g.append((x[:len(a)], x[len(a):]))
        hits += abs(diff(g)) >= abs(d) - 1e-12
    return d, hits / n


names = sorted({w for _, w in runs})
flats = [w for w in names if w[0] == 'a']
if flats:       # one run each says little
    names = [w for w in names if w not in flats]
for worlds in [[w] for w in names] + [flats] * bool(flats) + [names + flats]:
    ok = {arm: [x >= 0.9 for x in pooled(arm, worlds, 0)] for arm in ('before', 'after')}
    table = [[sum(ok[a]), len(ok[a]) - sum(ok[a])] for a in ok]
    print(f'\n{"+".join(worlds)}: reached 90 %: before {sum(ok["before"])}/{len(ok["before"])}, after {sum(ok["after"])}/{len(ok["after"])}'
          f' (p {fisher_exact(table)[1]:.2f})')
    for col, name in enumerate(COLS):
        b, a = pooled('before', worlds, col), pooled('after', worlds, col)
        if not b or not a:
            continue
        d, p = p_value(worlds, col)
        print(f'  {name:11s} before {st.mean(b):8.3f} (median {st.median(b):.3f}, lowest {min(b):.3f})'
              f'  after {st.mean(a):8.3f} (median {st.median(a):.3f}, lowest {min(a):.3f})  diff {d:+.4f} p {p:.2f}')
