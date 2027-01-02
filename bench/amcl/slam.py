#!/usr/bin/env python3
"""slam_toolbox on the recordings, with the settings of oomwoo_sim_support. Runs inside the dev image, like replay.py (bench/amcl/slam.sh starts it):

  python3 slam.py map BAG OUT_BASE                       build the pose graph of a world: the scans of a run along their true poses
  python3 slam.py locate BAG MAP_BASE OUT.json --odom wheel|node|sim --pose x,y,yaw [--rate 3] [--noise 0.01] [--drop 0.05]
                                                         localize another run of the same world on it, and compare /pose with the truth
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
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import SerializePoseGraph
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

ap = argparse.ArgumentParser()
ap.add_argument('what', choices=('map', 'locate'))
ap.add_argument('bag')
ap.add_argument('map')
ap.add_argument('out', nargs='?')
ap.add_argument('--odom', default='wheel', choices=('wheel', 'node', 'sim'))
ap.add_argument('--pose', default='0,0,0')
ap.add_argument('--rate', type=float, default=3.0)
ap.add_argument('--noise', type=float, default=0.01)
ap.add_argument('--drop', type=float, default=0.05)
ap.add_argument('--params', default='/ros_ws/install/oomwoo_sim_support/share/oomwoo_sim_support/config/mapper_params_localization.yaml')
ap.add_argument('--set', nargs='*', default=[], help='other settings of slam_toolbox, name=value')
a = ap.parse_args()
start = [float(v) for v in a.pose.split(',')]
mapping = a.what == 'map'
tmp = tempfile.mkdtemp()
shutil.copytree(a.bag, f'{tmp}/bag')
p = yaml.safe_load(open(a.params))['slam_toolbox']['ros__parameters']
p.update({'use_sim_time': True, **{k: yaml.safe_load(v) for k, v in (s.split('=') for s in a.set)}})
if mapping:
    p.update({'mode': 'mapping', 'do_loop_closing': False, 'minimum_travel_distance': 0.25, 'minimum_travel_heading': 0.35})
else:
    p.update({'mode': 'localization', 'map_file_name': a.map, 'map_start_pose': start})
yaml.safe_dump({'slam_toolbox': {'ros__parameters': p}}, open(f'{tmp}/slam.yaml', 'w'))
slam = subprocess.Popen(['ros2', 'run', 'slam_toolbox', 'sync_slam_toolbox_node' if mapping else 'localization_slam_toolbox_node', '--ros-args', '-r',
                         '__node:=slam_toolbox', '--params-file', f'{tmp}/slam.yaml'], stdout=open(f'{tmp}/slam.log', 'w'), stderr=subprocess.STDOUT,
                        env={**os.environ, 'GLOG_minloglevel': '2'})
rclpy.init()
n = Node('slam_replay')
truth, got = [], []


def row(m, q):
    o = q.orientation
    return [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, q.position.x, q.position.y,
            math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))]


tf = TransformBroadcaster(n)


def send(stamp, x, y, w):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'odom', 'base_footprint'
    t.transform.translation.x, t.transform.translation.y = float(x), float(y)
    t.transform.rotation.z, t.transform.rotation.w = math.sin(w / 2), math.cos(w / 2)
    tf.sendTransform(t)


def on_truth(m):
    truth.append(row(m, m.pose))
    if mapping:                         # the frame of the odometry is that of the map then
        send(m.header.stamp, *truth[-1][1:])


odo, waiting, first = None, [], []
if a.odom == 'node' and not mapping:
    sys.path.insert(0, '/loc')
    from scan_odometry import ScanOdometry
    odo = ScanOdometry()


def on_wheels(m):
    r = row(m, m.pose.pose)
    if odo:
        odo.on_wheels(*r)
        while waiting and waiting[0][0] <= r[0]:
            odo.on_scan(*waiting.pop(0), lidar)
        send(m.header.stamp, *odo.pose)
        return
    if not first:
        first.append(r)
    f = first[0]
    c, s = math.cos(f[3]), math.sin(f[3])
    send(m.header.stamp, c * (r[1] - f[1]) + s * (r[2] - f[2]), c * (r[2] - f[2]) - s * (r[1] - f[1]), r[3] - f[3])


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


many = QoSProfile(depth=1000, reliability=qos_profile_sensor_data.reliability)
n.create_subscription(PoseStamped, '/ground_truth/pose', on_truth, many)
if not mapping:
    n.create_subscription(Odometry, {'sim': '/odom'}.get(a.odom, '/odom_wheel'), on_wheels, many)
n.create_subscription(PoseWithCovarianceStamped, '/pose', lambda m: got.append(row(m, m.pose.pose)), many)
scans = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
n.create_subscription(LaserScan, '/scan_bag', on_scan, qos_profile_sensor_data)
bag = rosbag2_py.SequentialCompressionReader() if glob.glob(f'{tmp}/bag/*.zstd') else rosbag2_py.SequentialReader()
bag.open(rosbag2_py.StorageOptions(uri=f'{tmp}/bag', storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
bag.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
still = deserialize_message(bag.read_next()[1], TFMessage)
place, lidar, k = {t.child_frame_id: t for t in still.transforms}, (0.0, 0.0, 0.0), 'base_scan'
while k in place:
    v, q = place[k].transform.translation, place[k].transform.rotation
    w = 2 * math.atan2(q.z, q.w)
    lidar = v.x + math.cos(w) * lidar[0] - math.sin(w) * lidar[1], v.y + math.sin(w) * lidar[0] + math.cos(w) * lidar[1], w + lidar[2]
    k = place[k].header.frame_id
fixed = n.create_publisher(TFMessage, '/tf_static', QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
fixed.publish(still)


def order(transition):
    """Lifecycle by hand: slam_toolbox is a managed node."""
    for _ in range(20):
        r = subprocess.run(['ros2', 'lifecycle', 'set', '/slam_toolbox', transition], capture_output=True, text=True)
        if 'successful' in r.stdout:
            return
        time.sleep(1.0)
    print(f'{transition} failed:', r.stdout, r.stderr, open(f'{tmp}/slam.log').read()[-1500:])
    sys.exit(2)


time.sleep(2.0)
order('configure')
order('activate')
play = subprocess.Popen(['ros2', 'bag', 'play', f'{tmp}/bag', '--rate', str(a.rate), '--delay', '3', '--remap', '/scan:=/scan_bag', '--topics', '/scan', '/ground_truth/pose',
                         '/clock', *([] if mapping else ['/odom' if a.odom == 'sim' else '/odom_wheel'])], stdout=open(f'{tmp}/play.log', 'w'), stderr=subprocess.STDOUT)
while play.poll() is None:
    for _ in range(200):
        rclpy.spin_once(n, timeout_sec=0.01)
if mapping:
    c = n.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    c.wait_for_service(10.0)
    f = c.call_async(SerializePoseGraph.Request(filename=a.map))
    rclpy.spin_until_future_complete(n, f, timeout_sec=60.0)
    print('serialized', a.map, f.result(), 'from', len(got), 'scans')
slam.terminate()
t = np.array(truth)
t = t[np.concatenate([[True], np.diff(t[:, 0]) > 0])]
t[:, 3] = np.unwrap(t[:, 3])
if len(got) < 20:
    print('only', len(got), 'poses', open(f'{tmp}/slam.log').read()[-1500:])
    sys.exit(3)
g = np.array(got)
g = g[(g[:, 0] >= t[0, 0]) & (g[:, 0] <= t[-1, 0])]
e = np.hypot(g[:, 1] - np.interp(g[:, 0], t[:, 0], t[:, 1]), g[:, 2] - np.interp(g[:, 0], t[:, 0], t[:, 2]))
ey = np.degrees(np.abs(np.angle(np.exp(1j * (g[:, 3] - np.interp(g[:, 0], t[:, 0], t[:, 3]))))))
dt = np.minimum(np.diff(g[:, 0], append=g[-1, 0]), 5.0)
r = {'name': f'slam_toolbox {a.odom}', 'poses': len(g), 'median_cm': round(100 * float(np.median(e)), 1), 'p90_cm': round(100 * float(np.percentile(e, 90)), 1),
     'p99_cm': round(100 * float(np.percentile(e, 99)), 1), 'max_cm': round(100 * float(e.max()), 1), 'over_30cm_s': round(float(dt[e > 0.3].sum()), 1),
     'yaw_median': round(float(np.median(ey)), 2), 'yaw_p90': round(float(np.percentile(ey, 90)), 2), 'set': a.set}
print(json.dumps(r), flush=True)
lost = e > 0.3
print('over 30 cm:', ' '.join(f'{g[i, 0] - t[0, 0]:.0f}s:{100 * e[i]:.0f}cm' for i in np.flatnonzero(lost)[:: max(1, int(lost.sum() / 12))]), '| poses', len(g), 'of', len(truth), flush=True)
shutil.copy(f'{tmp}/slam.log', (a.out or a.map) + '.log')
np.savez_compressed((a.out or a.map) + '.npz', poses=g, truth=t)
if a.out:
    json.dump({'bag': a.bag, 'odom': a.odom, 'results': [r]}, open(a.out, 'w'), indent=1)
