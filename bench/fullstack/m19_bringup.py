#!/usr/bin/env python3
"""M19: summarise the Nav2 bring-up stress test (tools/m19_bringup.sh), per arm.

    python3 bench/fullstack/m19_bringup.py results/fullstack/m19 [--label bu]

Per run (results/fullstack/m19/<inst>/<label>/runK/{meta,launch.log}):
- active: both lifecycle managers reported "Managed nodes are active" within the wait;
- fail_send: "failed to send response to <service> (timeout)" warnings, by service;
- transition gaps: for every "Configuring X" / "Activating X" a lifecycle manager logs, the time to its next message
  (X's change_state round trip, including X's own on_configure / on_activate and any wait for the response);
- tails: the time from X's last log line inside that window to the manager's next message. That is roughly how long
  the response took once X had finished the transition (X logs "Creating bond" at the end of on_activate). With the Fast
  DDS defaults a response is dropped after 100 ms, so a tail well above 100 ms in arm B is a response arm A would have lost.
"""
import argparse
import glob
import os
import re
import statistics as st
from collections import Counter, defaultdict

LM = re.compile(r'\[INFO\] \[(\d+\.\d+)\] \[(lifecycle_manager_\w+|oomwoo_keepout_lifecycle_manager)\]: '
                r'(?:\x1b\[[0-9;]*m)*(Configuring|Activating|Managed nodes are active)\s*(\w*)')
PROC = re.compile(r'^\[([\w]+)-\d+\] \[\w+\] \[(\d+\.\d+)\]')
FAIL = re.compile(r'\[(\d+\.\d+)\] \[[\w.]+\]: failed to send response to (\S+) \(timeout\)')


def parse_meta(path):
    meta = {}
    for line in open(path):
        k, _, v = line.strip().partition('=')
        meta[k] = v
    return meta


def parse_run(d):
    meta = parse_meta(os.path.join(d, 'meta'))
    log = os.path.join(d, 'launch.log')
    events = defaultdict(list)   # manager -> [(t, verb, node)]
    fails = []
    proc_t = defaultdict(list)   # launch process name -> [t of each log line]
    with open(log, errors='replace') as f:
        for line in f:
            m = PROC.match(line)
            if m:
                proc_t[m.group(1)].append(float(m.group(2)))
            m = LM.search(line)
            if m:
                events[m.group(2)].append((float(m.group(1)), m.group(3), m.group(4)))
                continue
            m = FAIL.search(line)
            if m:
                fails.append((float(m.group(1)), m.group(2)))
    gaps = []          # (gap_s, manager, verb, node, tail_s)
    stuck = []         # (manager, verb, node): last message of a manager that never got to "active"
    for mgr, ev in events.items():
        for (t, verb, node), (t2, _, _) in zip(ev, ev[1:]):
            if verb != 'Managed nodes are active':
                inside = [x for x in proc_t.get(node, []) if t <= x <= t2]
                tail = t2 - max(inside) if inside else None
                gaps.append((t2 - t, mgr, verb, node, tail))
        if ev and ev[-1][1] != 'Managed nodes are active':
            stuck.append((mgr, ev[-1][1], ev[-1][2]))
    return dict(dir=d, arm=meta.get('arm'), active=meta.get('active') == '1',
                waited=int(meta.get('waited_s', 0) or 0),
                load=float(meta.get('loadavg_start', '0').split()[0]),
                fails=fails, gaps=gaps, stuck=stuck)


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(round(q * (len(v) - 1))))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root')
    ap.add_argument('--label', default='bu')
    a = ap.parse_args()
    runs = [parse_run(d) for d in sorted(glob.glob(os.path.join(a.root, '*', a.label, 'run*')))
            if os.path.exists(os.path.join(d, 'meta')) and 'active=' in open(os.path.join(d, 'meta')).read()]
    for arm in sorted({r['arm'] for r in runs}):
        rs = [r for r in runs if r['arm'] == arm]
        hung = [r for r in rs if not r['active']]
        with_fail = [r for r in rs if r['fails']]
        svc = Counter(s for r in rs for _, s in r['fails'])
        gaps = [g for r in rs for g in r['gaps']]
        gv = [g[0] for g in gaps]
        print(f'== arm {arm}: {len(rs)} runs, {len(hung)} not active within the wait, '
              f'{len(with_fail)} with "failed to send response" ({sum(svc.values())} warnings)')
        if svc:
            print('   dropped responses by service: ' + ', '.join(f'{s} {n}' for s, n in svc.most_common()))
        for r in hung:
            print(f'   not active: {os.path.relpath(r["dir"], a.root)} stuck at {r["stuck"]} '
                  f'fails {[s for _, s in r["fails"]]} load {r["load"]}')
        for r in with_fail:
            if r['active']:
                print(f'   warning but active: {os.path.relpath(r["dir"], a.root)} fails {[s for _, s in r["fails"]]}')
        if gv:
            print(f'   change_state round trips: n={len(gv)} median {st.median(gv)*1000:.0f} ms, '
                  f'p95 {pct(gv, .95)*1000:.0f} ms, p99 {pct(gv, .99)*1000:.0f} ms, max {max(gv)*1000:.0f} ms')
            per_node = defaultdict(list)
            for g, mgr, verb, node, _ in gaps:
                per_node[f'{verb} {node}'].append(g)
            worst = sorted(gaps, reverse=True)[:6]
            print('   longest round trips: ' + ', '.join(f'{verb} {node} {g*1000:.0f} ms' for g, _, verb, node, _ in worst))
            tails = [(x[4], x[2], x[3]) for x in gaps if x[4] is not None]
            tv = [x[0] for x in tails]
            print(f'   tails (X done -> next manager message): n={len(tv)} median {st.median(tv)*1000:.0f} ms, '
                  f'p99 {pct(tv, .99)*1000:.0f} ms, max {max(tv)*1000:.0f} ms; '
                  f'over 100 ms: {sum(x > 0.1 for x in tv)}, over 250 ms: {sum(x > 0.25 for x in tv)}, '
                  f'over 1 s: {sum(x > 1.0 for x in tv)}')
            longt = sorted(tails, reverse=True)[:6]
            print('   longest tails: ' + ', '.join(f'{verb} {node} {t*1000:.0f} ms' for t, verb, node in longt))
        loads = [r['load'] for r in rs]
        print(f'   host loadavg(1 min) at start: median {st.median(loads):.1f}, max {max(loads):.1f}; '
              f'time to active (s, active runs): median {st.median([r["waited"] for r in rs if r["active"]] or [0])}')


if __name__ == '__main__':
    main()
