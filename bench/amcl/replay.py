#!/usr/bin/env python3
"""How far off is AMCL, for several settings at once, on one recorded run? Runs inside the dev image:

  python3 replay.py BAG_DIR OUT.json "name1: sigma_hit=0.1 alpha1=0.05" "name2: ..." [--rate 5] [--copies 2] [--pose 0,0,0]

One `ros2 bag play` feeds as many AMCL nodes as there are settings (times copies: AMCL is random). They do not publish TF; every
/amcl_pose they give is compared with the true pose at the same stamp. The odometry they get is made here, from a topic of the bag:
  --odom sim     /odom, what AMCL gets in the simulation: it knows when the robot is pushed sideways
  --odom wheel   /odom_wheel, what two wheel encoders tell: it does not (the default)
  --odom gyro    the way from /odom_wheel, the turns from a gyro (made from the true heading: 0.5 % scale error, 0.02 deg/s of bias)
  --odom bumper  the same, and no way ahead while a bumper is pressed (--bumps TRACE.jsonl, the "bump" rows of wedge_trace.py)
  --odom node    ScanOdometry of oomwoo_localization, mounted at /loc: the encoders and the LiDAR, no gyro
  --odom truth   /ground_truth/pose
and can be spoilt: --scale 1.02 reports 2 % more way than there was, --turn 1.02 2 % more turning. --noise 0.01 adds 1 cm of noise (sigma)
to the ranges, --drop 0.05 takes 5 % of them away. "alarms" counts how often the x y variance passes the limit of kidnap_recovery (0.6).
BAG (a directory of ros2 bag) needs /scan /tf_static /map /ground_truth/pose /clock and the odometry.
"""
import argparse
import glob
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
import rosbag2_py
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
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
ap.add_argument('--odom', default='wheel', choices=('wheel', 'gyro', 'bumper', 'node', 'sim', 'truth'))
ap.add_argument('--bumps')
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
source = {'truth': None, 'sim': '/odom'}.get(a.odom, '/odom_wheel')
pressed = np.array([json.loads(ln)[2] for ln in open(a.bumps) if ln.startswith('["bump"')]) if a.bumps else np.array([])
gyro = {}


waiting, odo = [], None
if a.odom == 'node':
    sys.path.insert(0, '/loc')
    from scan_odometry import ScanOdometry
    odo = ScanOdometry()


def node(m):
    """What scan_odometry_node does with a message of the wheels."""
    r = row(m, m.pose.pose)
    odo.on_wheels(*r)
    while waiting and waiting[0][0] <= r[0]:
        odo.on_scan(*waiting.pop(0), lidar)
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = m.header.stamp, 'odom', 'base_footprint'
    x, y, w = (float(v) for v in odo.pose)
    t.transform.translation.x, t.transform.translation.y = x, y
    t.transform.rotation.z, t.transform.rotation.w = math.sin(w / 2), math.cos(w / 2)
    tf.sendTransform(t)


def on_wheels(m):
    """The encoders, and for --odom gyro and bumper the heading of a gyro in their place."""
    if odo:
        node(m)
        return
    if a.odom in ('gyro', 'bumper'):
        if not truth:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        r = row(m, m.pose.pose)
        last = gyro.get('last')
        if last is None:
            gyro.update(last=(t, r, truth[-1][3]), x=0.0, y=0.0, yaw=0.0)
            return
        t0, r0, h0 = last
        ahead = (r[1] - r0[1]) * math.cos(r0[3]) + (r[2] - r0[2]) * math.sin(r0[3])
        k = np.searchsorted(pressed, t + 0.02)
        if a.odom == 'bumper' and k and t - pressed[k - 1] < 0.15:
            ahead = min(ahead, 0.0)
        turn = 1.005 * math.remainder(truth[-1][3] - h0, 2 * math.pi) + math.radians(0.02) * (t - t0)
        gyro.update(last=(t, r, truth[-1][3]), x=gyro['x'] + ahead * math.cos(gyro['yaw'] + turn / 2),
                    y=gyro['y'] + ahead * math.sin(gyro['yaw'] + turn / 2), yaw=gyro['yaw'] + turn)
        p = m.pose.pose
        p.position.x, p.position.y = gyro['x'], gyro['y']
        p.orientation.x = p.orientation.y = 0.0
        p.orientation.z, p.orientation.w = math.sin(gyro['yaw'] / 2), math.cos(gyro['yaw'] / 2)
    odometry(m, m.pose.pose)


if source:
    n.create_subscription(Odometry, source, on_wheels, many)
rng = np.random.default_rng(1)


def on_scan(m):
    r = np.array(m.ranges, np.float32)
    r += rng.normal(0.0, a.noise, r.size).astype(np.float32) * np.isfinite(r)
    r[rng.random(r.size) < a.drop] = math.inf
    m.ranges = r.tolist()
    scans.publish(m)
    if odo:
        hit = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        waiting.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, r[hit].astype(float),
                        (m.angle_min + np.arange(r.size) * m.angle_increment)[hit]))


spoil = a.noise > 0 or a.drop > 0 or a.odom == 'node'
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
bag = rosbag2_py.SequentialCompressionReader() if glob.glob(f'{tmp}/bag/*.zstd') else rosbag2_py.SequentialReader()
bag.open(rosbag2_py.StorageOptions(uri=f'{tmp}/bag', storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
bag.set_filter(rosbag2_py.StorageFilter(topics=['/map', '/tf_static']))
while bag.has_next() and len(still) < 2:
    name, data, _ = bag.read_next()
    still.setdefault(name, deserialize_message(data, OccupancyGrid if name == '/map' else TFMessage))
place, lidar, k = {t.child_frame_id: t for t in still['/tf_static'].transforms}, (0.0, 0.0, 0.0), 'base_scan'
while k in place:
    v, q = place[k].transform.translation, place[k].transform.rotation
    w = 2 * math.atan2(q.z, q.w)
    lidar = v.x + math.cos(w) * lidar[0] - math.sin(w) * lidar[1], v.y + math.sin(w) * lidar[0] + math.cos(w) * lidar[1], w + lidar[2]
    k = place[k].header.frame_id
print('the LiDAR sits at', lidar, flush=True)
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
