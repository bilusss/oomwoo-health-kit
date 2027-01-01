#!/usr/bin/env python3
"""Carry the robot off again and again and have it find its dock, in a running dock_cycle.launch.py.

  python3 seek_probe.py --out seek.jsonl --dock X Y YAW_DEG --places "x,y,yaw x,y,yaw ..." [--limit 1500]

Run the launch with accept_confidence:=2.0, so that no pose is good enough for localization_manager. For every place: put the
robot there, spoil its pose on the map by 1.7 m, wait until localization_manager sees it, call /dock_cycle/dock, and wait for the
dock.
One JSON line per place: how long each part took, how far it drove, the true pose in the bay, and the error of the pose
on the map before and after.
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
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--dock', type=float, nargs=3, default=[-0.985, -1.0, 180.0], help='mouth in the map, yaw into the bay')
ap.add_argument('--places', required=True)
ap.add_argument('--limit', type=float, default=1500.0, help='sim seconds per place')
a = ap.parse_args()

rclpy.init()
n = Node('seek_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
S = {'pose': None, 'path': 0.0, 'status': {}, 'search': None, 'loc': '', 'bumps': 0, 'bump_t': -9.0, 'log': [], 'track': []}
tf = Buffer()
listener = TransformListener(tf, n)


def now():
    return n.get_clock().now().nanoseconds * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def on_pose(m):
    p = m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation)
    step = math.hypot(p[0] - S['pose'][0], p[1] - S['pose'][1]) if S['pose'] else 0.0
    S['path'] += step if step < 0.3 else 0.0
    S['pose'] = p
    if not S['track'] or now() - S['track'][-1][0] > 1.0:
        S['track'].append([round(now(), 1), *(round(v, 2) for v in p)])


def on_status(m):
    s = json.loads(m.data)
    if (s['state'], s['reason_code']) != (S['status'].get('state'), S['status'].get('reason_code')):
        S['log'].append([round(now(), 1), s['state'], s['reason_code']])
    S['status'] = s


def on_search(m):
    S['search'] = m.data
    S['log'].append([round(now(), 1), 'dock_search', m.data])


def on_drive(m):
    S['log'].append([round(now(), 1), 'dock_drive', m.data])


def on_bump(m):
    if m.contacts:
        S['bumps'] += now() - S['bump_t'] > 1.0
        S['bump_t'] = now()


def off():
    """How far the pose on the map is from the true one (m, deg)."""
    try:
        t = tf.lookup_transform('map', 'base_footprint', Time()).transform
    except TransformException:
        return None
    return [round(math.hypot(t.translation.x - S['pose'][0], t.translation.y - S['pose'][1]), 3),
            round(math.degrees(math.remainder(yaw_of(t.rotation) - S['pose'][2], 2 * math.pi)), 1)]


latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(PoseStamped, '/ground_truth/pose', on_pose, 20)
n.create_subscription(String, '/dock_cycle/status', on_status, latched)
n.create_subscription(String, '/dock_search/state', on_search, 10)
n.create_subscription(String, '/dock_drive/state', on_drive, 10)
n.create_subscription(Empty, '/localization_lost', lambda m: S.__setitem__('loc', 'lost'), 10)
for side in ('left', 'right'):
    n.create_subscription(Contacts, f'/bumper_{side}/contact', on_bump, 10)
carry = n.create_publisher(PoseStamped, '/kidnap_injector/kidnap_to', 10)
spoil = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
home = n.create_client(Trigger, '/dock_cycle/dock')


def spin(until, limit):
    end, wall = now() + limit, time.time() + 4 * limit + 120
    while rclpy.ok() and now() < end and time.time() < wall:
        rclpy.spin_once(n, timeout_sec=0.05)
        if until():
            return True
    return False


while not (S['pose'] and now() > 0):
    rclpy.spin_once(n, timeout_sec=0.2)
spin(lambda: S['status'].get('state') == 'docked', 300.0)
home.wait_for_service(timeout_sec=60.0)
spin(lambda: off() is not None, 120.0)
spin(lambda: False, 5.0)
out = open(a.out, 'w')
for k, place in enumerate(a.places.split()):
    x, y, yaw = map(float, place.split(','))
    S.update(log=[], search=None, loc='', bumps=0, track=[])
    m = PoseStamped()
    m.pose.position.x, m.pose.position.y = x, y
    m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    carry.publish(m)
    there = spin(lambda: math.hypot(S['pose'][0] - x, S['pose'][1] - y) < 0.1, 20.0)
    w = PoseWithCovarianceStamped()
    w.header.frame_id, w.header.stamp = 'map', n.get_clock().now().to_msg()
    w.pose.pose.position.x, w.pose.pose.position.y = x + 1.5, y - 0.8
    w.pose.pose.orientation.z, w.pose.pose.orientation.w = math.sin(yaw / 2 + 0.5), math.cos(yaw / 2 + 0.5)
    w.pose.covariance[0] = w.pose.covariance[7] = w.pose.covariance[35] = 0.01
    spoil.publish(w)
    seen = spin(lambda: S['loc'] == 'lost', 60.0)
    t0, p0, b0 = now(), S['path'], S['bumps']
    begin, before = [round(v, 2) for v in S['pose']], off()
    f = home.call_async(Trigger.Request())
    spin(f.done, 20.0)
    found = spin(lambda: S['search'] == 'FOUND' or S['status'].get('state') in ('error', 'docked'), a.limit) and S['search'] == 'FOUND'
    t1, p1 = now(), S['path']
    d_found = math.hypot(S['pose'][0] - a.dock[0], S['pose'][1] - a.dock[1])
    spin(lambda: S['status'].get('state') in ('error', 'docked'), a.limit)
    t2 = now()
    spin(lambda: False, 8.0)    # AMCL dates map -> odom 5 s ahead: TF shows a new pose that much later
    th = math.radians(a.dock[2])
    dx, dy = S['pose'][0] - a.dock[0], S['pose'][1] - a.dock[1]
    row = {'k': k, 'place': [x, y, yaw], 'there': there, 'seen': seen, 'begin': begin, 'found': found,
           'end': S['status'].get('state'), 'reason': S['status'].get('reason_code'), 'search_s': round(t1 - t0, 1),
           'search_m': round(p1 - p0, 1), 'found_at_m': round(d_found, 2), 'dock_s': round(t2 - t1, 1), 'bumps': S['bumps'] - b0,
           'searches': sum(e[1:] == ['dock_search', 'SEARCHING'] for e in S['log']),
           'lateral_mm': round(1000 * (math.cos(th) * dy - math.sin(th) * dx), 1),
           'yaw_deg': round(math.degrees(math.remainder(S['pose'][2] - th - math.pi, 2 * math.pi)), 2),
           'off_before': before, 'off_after': off(), 'log': S['log'], 'track': S['track']}
    out.write(json.dumps(row) + '\n')
    out.flush()
    print(json.dumps({key: v for key, v in row.items() if key not in ('log', 'track')}), flush=True)
    if S['status'].get('state') != 'docked':
        # put it into the dock by hand, so that the next place starts from there
        m.pose.position.x, m.pose.position.y = a.dock[0] + 0.05 * math.cos(th), a.dock[1] + 0.05 * math.sin(th)
        m.pose.orientation.z, m.pose.orientation.w = math.sin((th + math.pi) / 2), math.cos((th + math.pi) / 2)
        carry.publish(m)
        spin(lambda: S['status'].get('state') == 'docked', 120.0)
