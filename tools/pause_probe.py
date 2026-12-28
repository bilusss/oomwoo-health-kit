#!/usr/bin/env python3
"""Interrupt a coverage run and log what the robot does (oomwoo-ros2-tools branch planner-pause-resume).

  python3 pause_probe.py --out pauses.jsonl [--at 0.25 0.5 0.75] [--dock 0.5] [--hold 15]

At each coverage in --at: call /coverage_planner/pause, watch the robot stop (ground truth) and stay put for --hold s,
then call resume. At the ones also in --dock, drive back to the start pose through Nav2 while paused, as a trip to the
dock would. One JSON line per interruption; all times are sim seconds.
  stop_s, stop_m   from the pause call until standstill (under 1 cm/s for 0.3 s)
  confirm_s        from the pause call until the status says "paused" (before that: "stopping", Nav2 has not answered)
  drift_m          farthest from there during the hold
  dock             how the trip ended (reached / aborted / timeout), dock_m: how far it was
  move_s           from the resume call until the robot has moved 5 cm
"""
import argparse
import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--at', type=float, nargs='+', default=[0.25, 0.5, 0.75])
ap.add_argument('--dock', type=float, nargs='*', default=[0.5])
ap.add_argument('--hold', type=float, default=15.0)
a = ap.parse_args()

rclpy.init()
n = Node('pause_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
S = {'ratio': 0.0, 'xy': None, 'yaw': 0.0, 'state': None, 'start': None, 'hist': [], 'paused_t': None}


def on_pose(m):
    q = m.pose.orientation
    S['xy'] = (m.pose.position.x, m.pose.position.y)
    S['yaw'] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    if S['start'] is None:
        S['start'] = (*S['xy'], S['yaw'])
    S['hist'] = [h for h in S['hist'] if now() - h[0] < 1.0] + [(now(), *S['xy'])]


def on_status(m):
    state = json.loads(m.data)['state']
    if state == 'paused' and S['state'] != 'paused':
        S['paused_t'] = now()
    S['state'] = state


def now():
    return n.get_clock().now().nanoseconds * 1e-9


def dist(p, q):
    return math.hypot(p[0] - q[0], p[1] - q[1])


def spin(until, limit):
    end = now() + limit
    while rclpy.ok() and now() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
        if until():
            return True
    return False


latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(Float32, '/coverage_meter/ratio', lambda m: S.__setitem__('ratio', m.data), 10)
n.create_subscription(PoseStamped, '/ground_truth/pose', on_pose, 20)
n.create_subscription(String, '/coverage_planner/status', on_status, latched)
nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')
clients = {k: n.create_client(Trigger, f'/coverage_planner/{k}') for k in ('pause', 'resume')}


def call(name):
    f = clients[name].call_async(Trigger.Request())
    spin(f.done, 10.0)
    return bool(f.done() and f.result().success)


def still():
    h = [x for x in S['hist'] if now() - x[0] <= 0.3]
    return len(h) > 3 and dist(h[0][1:], h[-1][1:]) < 0.003


def trip():
    """Drive to the start pose; Nav2 has no other customer while the job is paused."""
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = 'map'
    g.pose.pose.position.x, g.pose.pose.position.y = S['start'][:2]
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(S['start'][2] / 2), math.cos(S['start'][2] / 2)
    f = nav.send_goal_async(g)
    if not spin(f.done, 10.0) or not f.result().accepted:
        return 'rejected'
    r = f.result().get_result_async()
    if not spin(r.done, 180.0):
        f.result().cancel_goal_async()
        return 'timeout'
    return {4: 'reached', 6: 'aborted'}.get(r.result().status, str(r.result().status))


out = open(a.out, 'w')
for at in a.at:
    while rclpy.ok() and not (S['ratio'] >= at and S['state'] in ('cleaning', 'recovering')):
        rclpy.spin_once(n, timeout_sec=0.1)
        if S['state'] in ('done', 'cancelled'):
            raise SystemExit(0)
    row = {'at': at, 'state': S['state'], 'ratio': round(S['ratio'], 4), 't': round(now(), 2)}
    t0, p0 = now(), S['xy']
    row['paused'] = call('pause')
    spin(still, 10.0)
    row['stop_s'], p1 = round(now() - t0, 2), S['xy']
    row['stop_m'] = round(dist(p0, p1), 3)
    far = [0.0]
    spin(lambda: far.__setitem__(0, max(far[0], dist(p1, S['xy']))), a.hold)
    row['drift_m'] = round(far[0], 3)
    row['confirm_s'] = round(S['paused_t'] - t0, 2) if S['paused_t'] and S['paused_t'] >= t0 else None
    if at in a.dock:
        row['dock_m'] = round(dist(S['xy'], S['start']), 2)
        row['dock'] = trip()
        row['dock_err_m'] = round(dist(S['xy'], S['start']), 2)
        row['dock_ratio'] = round(S['ratio'], 4)
    t1, p2 = now(), S['xy']
    row['resumed'] = call('resume')
    row['move_s'] = round(now() - t1, 2) if spin(lambda: dist(p2, S['xy']) > 0.05, 30.0) else None
    out.write(json.dumps(row) + '\n')
    out.flush()
    print(json.dumps(row), flush=True)
