#!/usr/bin/env python3
"""Wait until GitHub runs of the fork have ended:  python3 tools/watch_runs.py RUN_ID... [--hours 1.9]   (exit 0: all ended)"""
import argparse
import json
import subprocess
import time

ap = argparse.ArgumentParser()
ap.add_argument('runs', nargs='+')
ap.add_argument('--hours', type=float, default=1.9)
ap.add_argument('--any', action='store_true', help='stop as soon as one of them has ended')
a = ap.parse_args()
end, left = time.time() + 3600 * a.hours, list(a.runs)
while left and time.time() < end:
    for r in list(left):
        p = subprocess.run(['gh', 'run', 'view', r, '-R', 'bilusss/oomwoo-ros2-tools', '--json', 'status,conclusion,displayTitle'], capture_output=True, text=True)
        if p.returncode == 0:
            d = json.loads(p.stdout)
            if d['status'] == 'completed':
                print(r, d['conclusion'], d['displayTitle'][:90], flush=True)
                left.remove(r)
    if left and (a.any and len(left) < len(a.runs)):
        break
    if left:
        time.sleep(120)
print('still running:', *left) if left else print('all ended')
