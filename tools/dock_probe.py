#!/usr/bin/env python3
"""Watch a dock cycle run from /dock_cycle/start until the robot is back in the dock with the floor done.

  python3 dock_probe.py --out dock.jsonl [--limit 3600]

One JSON line per change of /dock_cycle/status (with the true pose, the battery and the coverage), one per docking, and a
summary at the end: how often it charged, how every docking ended (true lateral and angular error in the bay), coverage.
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--limit', type=float, default=3600.0, help='sim seconds')
ap.add_argument('--dock', type=float, nargs=3, default=[-0.985, -1.0, 180.0], help='mouth in the map, yaw into the bay')
ap.add_argument('--commands', nargs='*', default=[], help='SECONDS:NAME after the start, e.g. 60:dock 90:start; '
                'kidnap carries the robot off and spoils its pose on the map')
a = ap.parse_args()

rclpy.init()
n = Node('dock_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
S = {'ratio': None, 'pose': None, 'path': 0.0, 'level': None, 'status': {}, 'drive': None, 'search': None}
tf = Buffer()
listener = TransformListener(tf, n)
rows, out = [], open(a.out, 'w')


def now():
    return n.get_clock().now().nanoseconds * 1e-9


def in_dock():
    """Depth into the bay, lateral and heading error of the true pose (m, m, deg)."""
    x, y, th = S['pose']
    yaw = math.radians(a.dock[2])
    dx, dy = x - a.dock[0], y - a.dock[1]
    return (math.cos(yaw) * dx + math.sin(yaw) * dy, math.cos(yaw) * dy - math.sin(yaw) * dx,
            math.degrees(math.remainder(th - yaw - math.pi, 2 * math.pi)))


def pose_error():
    """How far the pose on the map is from the true one (m, deg)."""
    try:
        t = tf.lookup_transform('map', 'base_footprint', Time()).transform
    except TransformException:
        return None
    yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
    return [round(math.hypot(t.translation.x - S['pose'][0], t.translation.y - S['pose'][1]), 3),
            round(math.degrees(math.remainder(yaw - S['pose'][2], 2 * math.pi)), 1)]


def note(**row):
    row = {'t': round(now(), 1), **row, 'battery': S['level'] and round(S['level'], 3), 'coverage': S['ratio'] and round(S['ratio'], 3),
           'pose': S['pose'] and [round(v, 3) for v in S['pose']], 'off': S['pose'] and pose_error(), 'path': round(S['path'], 1)}
    rows.append(row)
    out.write(json.dumps(row) + '\n')
    out.flush()
    print(json.dumps(row), flush=True)


def on_pose(m):
    q = m.pose.orientation
    p = (m.pose.position.x, m.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    step = math.hypot(p[0] - S['pose'][0], p[1] - S['pose'][1]) if S['pose'] else 0.0
    S['path'] += step if step < 0.3 else 0.0            # carried, not driven
    S['pose'] = p


def on_status(m):
    s = json.loads(m.data)
    if (s['state'], s['reason_code']) != (S['status'].get('state'), S['status'].get('reason_code')):
        S['status'] = s
        extra = {}
        if s['state'] == 'docked' and S['pose']:
            d, lat, off = in_dock()
            extra = {'depth_mm': round(d * 1000), 'lateral_mm': round(lat * 1000, 1), 'yaw_deg': round(off, 2)}
        note(state=s['state'], reason=s['reason_code'], source=s['source'], **extra)
    S['status'] = s


def on_drive(m):
    note(drive=m.data)


latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(PoseStamped, '/ground_truth/pose', on_pose, 20)
n.create_subscription(Float32, '/coverage_meter/ratio', lambda m: S.__setitem__('ratio', m.data), 10)
n.create_subscription(BatteryState, '/battery_state', lambda m: S.__setitem__('level', m.percentage), 10)
n.create_subscription(String, '/dock_cycle/status', on_status, latched)
n.create_subscription(String, '/dock_drive/state', on_drive, 10)
n.create_subscription(String, '/dock_search/state', lambda m: note(search=m.data), 10)
spoil = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
clients = {k: n.create_client(Trigger, f'/dock_cycle/{k}') for k in ('start', 'pause', 'dock', 'stop')}
clients['kidnap'] = n.create_client(Trigger, '/kidnap_injector/kidnap')


def spin(until, limit):
    end, wall = now() + limit, time.time() + 4 * limit + 600
    while rclpy.ok() and now() < end and time.time() < wall:
        rclpy.spin_once(n, timeout_sec=0.05)
        if until():
            return True
    return False


def call(name):
    clients[name].wait_for_service(timeout_sec=30.0)
    f = clients[name].call_async(Trigger.Request())
    spin(f.done, 20.0)
    if name == 'kidnap':        # the simulated odometry jumps along, so AMCL has to be told something wrong
        x, y, yaw = S['pose']
        m = PoseWithCovarianceStamped()
        m.header.frame_id, m.header.stamp = 'map', n.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x + 1.5, y - 0.8
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2 + 0.5), math.cos(yaw / 2 + 0.5)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.01
        m.pose.covariance[35] = 0.01
        spoil.publish(m)
    note(call=name, success=f.done() and f.result().success, message=f.result().message if f.done() else 'no answer')


while not (S['pose'] and now() > 0):
    rclpy.spin_once(n, timeout_sec=0.2)
spin(lambda: S['status'].get('state') == 'docked', 120.0)
spin(lambda: S['ratio'] is not None, 60.0)
t0 = now()
call('start')
for c in a.commands:
    t, name = c.split(':')
    spin(lambda: now() - t0 >= float(t), float(t) + 1)
    call(name)
done = spin(lambda: S['status'].get('state') == 'docked' and S['status']['reason_code'] == '' and now() - t0 > 30.0
            or S['status'].get('state') == 'error', a.limit)
spin(lambda: False, 3.0)
docked = [r for r in rows if r.get('state') == 'docked' and r['t'] > t0]
note(summary=True, ok=S['status'].get('state') == 'docked' and done, seconds=round(now() - t0),
     charges=sum(r['reason'] == 'CHARGING_TO_RESUME' for r in docked), dockings=len(docked),
     attempts=sum(r.get('drive') == 'SEARCH' for r in rows), regroups=sum(r.get('drive') == 'REGROUP' for r in rows),
     searches=sum(r.get('search') == 'SEARCHING' for r in rows), found=sum(r.get('search') == 'FOUND' for r in rows),
     worst_lateral_mm=max([abs(r['lateral_mm']) for r in docked], default=None),
     worst_yaw_deg=max([abs(r['yaw_deg']) for r in docked], default=None))
