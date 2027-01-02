#!/usr/bin/env python3
"""Send the robot home from where it stands, and say how that went. For tools/home_from.sh, inside the dev image.

  python3 home_probe.py LABEL [LIMIT_S]      one JSON line: docked or not, seconds, metres, and the reasons on the way
"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

label, limit = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 900.0
rclpy.init()
n = Node('home_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
seen, way = [], {'at': None, 'm': 0.0}


def on_pose(m):
    p = m.pose.position.x, m.pose.position.y
    if way['at']:
        way['m'] += math.dist(p, way['at'])
    way['at'] = p


n.create_subscription(String, '/dock_cycle/status', lambda m: seen.append((now(), json.loads(m.data))),
                      QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(PoseStamped, '/ground_truth/pose', on_pose, 10)
state, dock = n.create_client(GetState, '/bt_navigator/get_state'), n.create_client(Trigger, '/dock_cycle/dock')


def now():
    return n.get_clock().now().nanoseconds * 1e-9


def spin(s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)


def call(client, request):
    f = client.call_async(request)
    rclpy.spin_until_future_complete(n, f, timeout_sec=5.0)
    return f.result()


end = time.time() + 120
while time.time() < end:
    spin(1.0)
    r = call(state, GetState.Request()) if state.service_is_ready() else None
    if r and r.current_state.id == 3 and dock.service_is_ready() and seen and way['at']:
        break
else:
    print(json.dumps({'label': label, 'ok': False, 'why': 'Nav2 did not come up'}))
    sys.exit(0)
spin(4.0)
start, t0, k = way['at'], now(), len(seen)
way['m'] = 0.0
call(dock, Trigger.Request())
while now() - t0 < limit:
    spin(0.5)
    if seen[-1][1]['state'] in ('docked', 'error') and len(seen) > k:
        break
last = seen[-1][1]
print(json.dumps({'label': label, 'ok': last['state'] == 'docked', 'seconds': round(now() - t0), 'metres': round(way['m'], 1), 'from': [round(v, 2) for v in start],
                  'to': [round(v, 2) for v in way['at']], 'end': last['state'], 'reasons': [f'{s["state"]} {s["reason_code"]}'.strip() for _, s in seen[k:]]}), flush=True)
