#!/usr/bin/env python3
"""How far off is AMCL, for several settings at once, on one recorded run? Runs inside the dev image:

  python3 replay.py BAG_DIR OUT.json "name1: sigma_hit=0.1 alpha1=0.05" "name2: ..." [--rate 5] [--copies 2] [--pose 0,0,0]

One `ros2 bag play` feeds as many AMCL nodes as there are settings (times copies: AMCL is random). They do not publish TF; every
/amcl_pose they give is compared with the true pose at the same stamp. The odometry they get is made here, from a topic of the bag:
  --odom sim     /odom, what AMCL gets in the simulation: it knows when the robot is pushed sideways
  --odom wheel   /odom_wheel, what two wheel encoders tell: it does not (the default)
  --odom truth   /ground_truth/pose
and can be spoilt: --scale 1.02 reports 2 % more way than there was, --turn 1.02 2 % more turning. --noise 0.01 adds 1 cm of noise (sigma)
to the ranges, --drop 0.05 takes 5 % of them away. "alarms" counts how often the x y variance passes the limit of kidnap_recovery (0.6).
BAG (a directory of ros2 bag) needs /scan /tf_static /map /ground_truth/pose /clock and the odometry.
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import tempfile
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

ap = argparse.ArgumentParser()
ap.add_argument('bag')
ap.add_argument('out')
ap.add_argument('settings', nargs='+')
ap.add_argument('--rate', type=float, default=5.0)
ap.add_argument('--copies', type=int, default=1)
ap.add_argument('--pose', default='0,0,0')
ap.add_argument('--odom', default='wheel', choices=('wheel', 'sim', 'truth'))
ap.add_argument('--scale', type=float, default=1.0)
ap.add_argument('--turn', type=float, default=1.0)
ap.add_argument('--noise', type=float, default=0.0)
ap.add_argument('--drop', type=float, default=0.0)
ap.add_argument('--params', default='/ros_ws/install/oomwoo_sim_support/share/oomwoo_sim_support/config/nav2_params.yaml')
a = ap.parse_args()
x, y, yaw = (float(v) for v in a.pose.split(','))
base = yaml.safe_load(open(a.params))['amcl']['ros__parameters']
# what sim_bringup.launch.py sets on top of the file
base.update({'use_sim_time': True, 'set_initial_pose': True, 'initial_pose': {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}, 'update_min_d': 0.15,
             'update_min_a': 0.1, 'z_hit': 0.95, 'z_rand': 0.05, 'max_beams': 120, 'tf_broadcast': False})
nodes, names, tmp = [], [], tempfile.mkdtemp()
shutil.copytree(a.bag, f'{tmp}/bag')         # a compressed bag is unpacked where it lies, and /bag is read-only
for s in a.settings:
    label, _, rest = s.partition(':')
    over = dict(p.split('=') for p in rest.split())
    for c in range(a.copies):
        name = f'amcl_{len(names)}'
        p = {**base, **{k: yaml.safe_load(v) for k, v in over.items()}}
        f = f'{tmp}/{name}.yaml'
        yaml.safe_dump({name: {'ros__parameters': p}}, open(f, 'w'))
        nodes.append(subprocess.Popen(['ros2', 'run', 'nav2_amcl', 'amcl', '--ros-args', '-r', f'__node:={name}', '--params-file', f, '-r',
                                       f'amcl_pose:=/{name}/pose', '-r', f'particle_cloud:=/{name}/cloud', '-r', f'initialpose:=/{name}/initialpose'],
                                      stdout=open(f'{tmp}/{name}.log', 'w'), stderr=subprocess.STDOUT))
        names.append((name, label.strip()))
        time.sleep(1.1)                 # AMCL seeds its random numbers with the time in seconds
manager = subprocess.Popen(['ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args', '-p', 'autostart:=true', '-p',
                            'bond_timeout:=0.0', '-p', 'node_names:=[' + ','.join(n for n, _ in names) + ']'],
                           stdout=open(f'{tmp}/manager.log', 'w'), stderr=subprocess.STDOUT)
rclpy.init()
n = Node('amcl_replay')
truth, got = [], {name: [] for name, _ in names}


def row(m, p):
    q = p.orientation
    return [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))]


tf, was, now = TransformBroadcaster(n), [None], [0.0, 0.0, 0.0]


def odometry(m, pose):
    """Go on by what the bag says, spoilt, and send it as odom -> base_footprint."""
    r = row(m, pose)
    if was[0] and r[0] > was[0][0]:
        dx, dy, dw = r[1] - was[0][1], r[2] - was[0][2], math.remainder(r[3] - was[0][3], 2 * math.pi)
        c, s = math.cos(was[0][3]), math.sin(was[0][3])
        ahead, left = a.scale * (c * dx + s * dy), a.scale * (c * dy - s * dx)
        c, s = math.cos(now[2]), math.sin(now[2])
        now[:] = now[0] + c * ahead - s * left, now[1] + s * ahead + c * left, now[2] + a.turn * dw
    elif was[0]:
        return
    was[0] = r
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = m.header.stamp, 'odom', 'base_footprint'
    t.transform.translation.x, t.transform.translation.y = now[0], now[1]
    t.transform.rotation.z, t.transform.rotation.w = math.sin(now[2] / 2), math.cos(now[2] / 2)
    tf.sendTransform(t)


def on_truth(m):
    truth.append(row(m, m.pose))
    if a.odom == 'truth':
        odometry(m, m.pose)


many = QoSProfile(depth=1000, reliability=qos_profile_sensor_data.reliability)
n.create_subscription(PoseStamped, '/ground_truth/pose', on_truth, many)
source = {'wheel': '/odom_wheel', 'sim': '/odom'}.get(a.odom)
if source:
    n.create_subscription(Odometry, source, lambda m: odometry(m, m.pose.pose), many)
rng = np.random.default_rng(1)


def on_scan(m):
    r = np.array(m.ranges, np.float32)
    r += rng.normal(0.0, a.noise, r.size).astype(np.float32) * np.isfinite(r)
    r[rng.random(r.size) < a.drop] = math.inf
    m.ranges = r.tolist()
    scans.publish(m)


spoil = a.noise > 0 or a.drop > 0
if spoil:
    scans = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    n.create_subscription(LaserScan, '/scan_bag', on_scan, qos_profile_sensor_data)
latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
for name, _ in names:
    n.create_subscription(PoseWithCovarianceStamped, f'/{name}/pose', 
                          lambda m, name=name: got[name].append(row(m, m.pose.pose) + [m.pose.covariance[0] + m.pose.covariance[7]]), latched)
end = time.time() + 30
while time.time() < end and 'Managed nodes are active' not in open(f'{tmp}/manager.log').read():
    rclpy.spin_once(n, timeout_sec=0.2)
# The map and the static transforms first, and only then the run: a node that gets its first scan when the robot has already driven
# off begins with a wrong pose.
still = {}
kept = [n.create_subscription(t, name, lambda m, name=name: still.setdefault(name, m), latched) for t, name in ((OccupancyGrid, '/map'), (TFMessage, '/tf_static'))]
subprocess.run(['ros2', 'bag', 'play', f'{tmp}/bag', '--rate', '5', '--delay', '2', '--playback-duration', '5', '--topics', '/map', '/tf_static'],
               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
for _ in range(50):
    rclpy.spin_once(n, timeout_sec=0.02)
for k in kept:
    n.destroy_subscription(k)
fixed = n.create_publisher(OccupancyGrid, '/map', latched), n.create_publisher(TFMessage, '/tf_static', latched)
fixed[0].publish(still['/map'])
fixed[1].publish(still['/tf_static'])
time.sleep(2.0)
play = subprocess.Popen(['ros2', 'bag', 'play', f'{tmp}/bag', '--rate', str(a.rate), '--delay', '3', *(['--remap', '/scan:=/scan_bag'] if spoil else []), '--topics', '/scan',
                         '/ground_truth/pose', '/clock', *([source] if source else [])], stdout=open(f'{tmp}/play.log', 'w'), stderr=subprocess.STDOUT)
while play.poll() is None:
    for _ in range(200):
        rclpy.spin_once(n, timeout_sec=0.01)
for p in (*nodes, manager):
    p.terminate()
t = np.array(truth)
t = t[np.concatenate([[True], np.diff(t[:, 0]) > 0])]
t[:, 3] = np.unwrap(t[:, 3])
res, raw = [], {'truth': t}
for name, label in names:
    g = np.array(got[name])
    if len(g) < 20:
        res.append({'name': label, 'poses': len(g), 'log': open(f'{tmp}/{name}.log').read()[-500:]})
        print(json.dumps(res[-1]), flush=True)
        continue
    raw[f'{label.strip()}|{name}'] = g = g[(g[:, 0] >= t[0, 0]) & (g[:, 0] <= t[-1, 0])]
    e = np.hypot(g[:, 1] - np.interp(g[:, 0], t[:, 0], t[:, 1]), g[:, 2] - np.interp(g[:, 0], t[:, 0], t[:, 2]))
    ey = np.degrees(np.abs(np.angle(np.exp(1j * (g[:, 3] - np.interp(g[:, 0], t[:, 0], t[:, 3]))))))
    m50, m90, m99 = np.percentile(e, (50, 90, 99)) * 100
    dt = np.minimum(np.diff(g[:, 0], append=g[-1, 0]), 5.0)
    loud = g[:, 4] >= 0.6
    y50, y90 = np.percentile(ey, (50, 90))
    res.append({'name': label, 'poses': len(g), 'first_s': round(float(g[0, 0] - t[0, 0]), 1), 'median_cm': round(m50, 1), 'p90_cm': round(m90, 1), 'p99_cm': round(m99, 1), 'max_cm': round(100 * float(e.max()), 1),
                'over_30cm_s': round(float(dt[e > 0.3].sum()), 1), 'alarms': int((loud[1:] & ~loud[:-1]).sum()),
                'yaw_median': round(y50, 2), 'yaw_p90': round(y90, 2)})
    print(json.dumps(res[-1]), flush=True)
json.dump({'bag': a.bag, 'odom': a.odom, 'scale': a.scale, 'turn': a.turn, 'results': res}, open(a.out, 'w'), indent=1)
np.savez_compressed(os.path.splitext(a.out)[0], **raw)
