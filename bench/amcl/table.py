#!/usr/bin/env python3
"""results/amcl/ROUND/*.json as one table per recording:  python3 bench/amcl/table.py results/amcl/2/*.json"""
import json
import os
import sys

for f in sys.argv[1:]:
    d = json.load(open(f))
    print(f'{os.path.basename(f)[:-5]}  (odometry {d["odom"]}, x {d["scale"]}, turn x {d["turn"]})')
    print(f'  {"":26s} {"median":>6s} {"90 %":>6s} {"99 %":>6s} {"most":>6s} cm  {"> 30 cm":>8s} {"alarms":>6s}  {"heading median":>14s} {"90 %":>5s}')
    for r in d['results']:
        if 'median_cm' not in r:
            print(f'  {r["name"]:26s} only {r["poses"]} poses')
            continue
        print(f'  {r["name"]:26s} {r["median_cm"]:6.1f} {r["p90_cm"]:6.1f} {r["p99_cm"]:6.1f} {r["max_cm"]:6.1f}     {r["over_30cm_s"]:6.0f} s {r["alarms"]:6d}  {r["yaw_median"]:14.2f} {r["yaw_p90"]:5.2f}')
