#!/usr/bin/env python3
"""What the tactile layer did in each run, from bump_map's and the planner's log lines in trace.jsonl.

    python3 bench/fullstack/tactile_log.py results/fullstack/SUB/INST/*/run*

Per run: contacts bump_map recorded, how many of them the map did not explain (v2: "N contacts; M map cells of
them not explained", v1: the planner's "N contact cells, M of them away from the map's obstacles"), how many it
forgot because the robot drove through them (v2 only), and the planner's largest bump costmap (v2, cells).
"""
import json
import os
import re
import sys


def main():
    print(f'{"run":40s} {"contacts":>8s} {"new":>5s} {"forgot":>6s} {"forget events":>13s} {"costmap cells":>13s}')
    for d in sys.argv[1:]:
        p = os.path.join(d, 'trace.jsonl')
        if not os.path.exists(p):
            continue
        contacts = new = forgot = events = cells = 0
        for line in open(p):
            r = json.loads(line)
            if r[0] != 'log':
                continue
            msg = r[5]
            m = re.search(r'bump_map: (\d+) contacts; (\d+) map cells', msg)
            if m:
                contacts, new = max(contacts, int(m.group(1))), max(new, int(m.group(2)))
            m = re.search(r'bump map: (\d+) contact cells, (\d+) of them away', msg)
            if m:
                contacts, new = max(contacts, int(m.group(1))), max(new, int(m.group(2)))
            m = re.search(r'forgot (\d+) contact', msg)
            if m:
                forgot += int(m.group(1))
                events += 1
            m = re.search(r'bump costmap: (\d+) cells', msg)
            if m:
                cells = max(cells, int(m.group(1)))
        tag = '/'.join(d.rstrip('/').split('/')[-3:])
        print(f'{tag:40s} {contacts:8d} {new:5d} {forgot:6d} {events:13d} {cells:13d}')


if __name__ == '__main__':
    main()
