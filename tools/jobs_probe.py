#!/usr/bin/env python3
"""Run several coverage jobs one after another in the same simulation (oomwoo-ros2-tools branch planner-next-job).

  python3 jobs_probe.py --out jobs.jsonl [--jobs full 0.3 full full]

The first job starts by itself (autostart). A job given as a number is cancelled at that coverage, "full" runs to its
end. After each one: wait until the status says so, rest --rest s, call /coverage_planner/start. One JSON line per job:
  state, reason    how it ended
  coverage         of the meter at the end of the job
  sim_s, path_m    from the start of the job (ground truth path)
  start            true pose when the job began
  drive_s          from the start call until the robot has moved 5 cm
  first_s, t90     when the meter first reported below 5 % again, and when it passed 90 %
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--jobs', nargs='+', default=['full', '0.3', 'full', 'full'])
ap.add_argument('--rest', type=float, default=5.0)
ap.add_argument('--grader', action='store_true', help='the planner listens to another source: reset the meter from here')
ap.add_argument('--limit', type=float, default=3600.0, help='sim seconds per job')
a = ap.parse_args()

rclpy.init()
n = Node('jobs_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
S = {'ratio': None, 'xy': None, 'path': 0.0, 'status': {}, 'log': []}


def now():
    return n.get_clock().now().nanoseconds * 1e-9


def on_pose(m):
    xy = (m.pose.position.x, m.pose.position.y)
    if S['xy'] is not None:
        S['path'] += math.hypot(xy[0] - S['xy'][0], xy[1] - S['xy'][1])
    S['xy'] = xy


def on_ratio(m):
    S['ratio'] = m.data
    S['log'].append((now(), m.data))


def on_status(m):
    S['status'] = json.loads(m.data)


def spin(until, limit):
    """Spin until the condition holds; False after limit sim seconds or 3 h of wall time."""
    end, wall = now() + limit, time.time() + 10800
    while rclpy.ok() and now() < end and time.time() < wall:
        rclpy.spin_once(n, timeout_sec=0.05)
        if until():
            return True
    return False


latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(Float32, '/coverage_meter/ratio', on_ratio, 10)
n.create_subscription(PoseStamped, '/ground_truth/pose', on_pose, 20)
n.create_subscription(String, '/coverage_planner/status', on_status, latched)
clients = {k: n.create_client(Trigger, f'/coverage_planner/{k}') for k in ('start', 'cancel')}
clients['reset'] = n.create_client(Trigger, '/coverage_meter/reset')


def call(name):
    c = clients[name]
    c.wait_for_service(timeout_sec=20.0)
    f = c.call_async(Trigger.Request())
    spin(f.done, 20.0)
    return f.result().success if f.done() else None


while not (S['status'] and S['xy'] and now() > 0):      # the clock and the stack come up
    rclpy.spin_once(n, timeout_sec=0.2)
out = open(a.out, 'a')
for i, what in enumerate(a.jobs):
    t0, answer = now(), None
    if i:
        S['log'] = [(t0, S['ratio'])]
        answer = call('start')
        if a.grader:
            call('reset')
    path0, start = S['path'], S['xy']
    ok = spin(lambda: S['status']['state'] in ('cleaning', 'recovering'), 300.0)
    moved = spin(lambda: S['path'] - path0 > 0.05, 60.0)
    drive = now() - t0
    # the meter must have started over before the job is judged by its ratio
    fresh = spin(lambda: S['ratio'] is not None and (not i or S['ratio'] < 0.05), 30.0)
    first = now() - t0
    if what != 'full' and spin(lambda: S['ratio'] >= float(what), a.limit):
        call('cancel')
    over = spin(lambda: S['status']['state'] in ('done', 'cancelled'), a.limit)
    t1 = now()
    spin(lambda: False, 2.5)                            # the meter's last report
    t90 = next((t - t0 for t, r in S['log'] if r >= 0.9 and t - t0 > first), None)
    row = {'job': i + 1, 'what': what, 'answer': answer, 'began': ok, 'moved': moved, 'fresh': fresh, 'over': over,
           'state': S['status']['state'], 'reason': S['status']['reason_code'], 'coverage': round(S['ratio'], 4),
           'sim_s': round(t1 - t0, 1), 'path_m': round(S['path'] - path0, 1), 'start': [round(v, 2) for v in start],
           'end': [round(v, 2) for v in S['xy']], 'drive_s': round(drive, 1), 'first_s': round(first, 1),
           't90': t90 and round(t90, 1)}
    out.write(json.dumps(row) + '\n')
    out.flush()
    print(json.dumps(row), flush=True)
    if not over:
        break
    spin(lambda: False, a.rest)
    if S['status']['state'] not in ('done', 'cancelled'):
        print('the status changed while nobody asked:', S['status'], flush=True)
