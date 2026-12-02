#!/usr/bin/env python3
"""Spatial trace for the living_room wedge study (M11). Read-only: volatile or transient-local subscriptions, no publishers.

  python3 wedge_trace.py --out /results/wedge/run_X.jsonl [--seconds 3600]

One JSON line per sample, flushed as it goes. t = host monotonic s at receipt, sim = latest /clock at receipt.
  ["plan",  t, sim, [[x, y], ...]]                     /coverage_planner/plan (latched Path), each time it changes
  ["gt",    t, sim, x, y, yaw]                         /ground_truth/pose, 10 Hz sub-sampled
  ["amcl",  t, sim, x, y, yaw]                         /amcl_pose
  ["bump",  t, sim, side, [names], x, y, z]            /bumper_{left,right}/contact: the other collision's name(s) and the
                                                       first contact point (world); at most one row per side per 0.1 s
  ["cmd",   t, sim, lin_x, ang_z]                      /cmd_vel
  ["odom",  t, sim, v, w]                              /odom twist, 10 Hz sub-sampled
  ["log",   t, sim, node, level, text]                 /rosout from the coverage stack (planner, Nav2 servers, meter)
"""

import argparse
import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Contacts
from rosgraph_msgs.msg import Clock

REL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=500)
BE = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=5)
LATCH = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
LOG_NODES = ("coverage_planner", "controller_server", "planner_server", "behavior_server", "bt_navigator", "coverage_meter",
             "coverage_regression_runner", "amcl", "velocity_smoother", "collision_monitor",
             "bump_map", "global_costmap", "local_costmap")   # M23: the tactile layer


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=3600.0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rclpy.init()
    node = Node("ohk_wedge_trace")
    lock = threading.Lock()
    f = open(a.out, "w")
    sim = [0.0]
    last = {}

    def w(row):
        with lock:
            f.write(json.dumps(row, separators=(",", ":")) + "\n")
            f.flush()

    def every(key, period):
        t = time.monotonic()
        if t - last.get(key, -1e9) >= period:
            last[key] = t
            return True
        return False

    def on_plan(m):
        pts = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in m.poses]
        if pts != last.get("plan"):         # the planner republishes the same plan every 2 s
            last["plan"] = pts
            w(["plan", time.monotonic(), sim[0], pts])

    def on_gt(m):
        if every("gt", 0.1):
            p = m.pose
            w(["gt", time.monotonic(), sim[0], round(p.position.x, 3), round(p.position.y, 3), round(yaw_of(p.orientation), 3)])

    def on_amcl(m):
        p = m.pose.pose
        w(["amcl", time.monotonic(), sim[0], round(p.position.x, 3), round(p.position.y, 3), round(yaw_of(p.orientation), 3)])

    def on_bump(side):
        def cb(m):
            if not m.contacts or not every("bump_" + side, 0.1):
                return
            names = sorted({c.collision2.name if "bumper" in c.collision1.name else c.collision1.name for c in m.contacts})
            c0 = m.contacts[0]
            x = y = z = None
            if c0.positions:
                x, y, z = round(c0.positions[0].x, 3), round(c0.positions[0].y, 3), round(c0.positions[0].z, 3)
            w(["bump", time.monotonic(), sim[0], side, names, x, y, z])
        return cb

    def on_odom(m):
        if every("odom", 0.1):
            w(["odom", time.monotonic(), sim[0], round(m.twist.twist.linear.x, 4), round(m.twist.twist.angular.z, 4)])

    def on_log(m):
        if any(m.name.endswith(n) for n in LOG_NODES):
            w(["log", time.monotonic(), sim[0], m.name, int(m.level), m.msg[:400]])

    node.create_subscription(Clock, "/clock", lambda m: sim.__setitem__(0, m.clock.sec + m.clock.nanosec / 1e9), BE)
    node.create_subscription(Path, "/coverage_planner/plan", on_plan, LATCH)
    node.create_subscription(PoseStamped, "/ground_truth/pose", on_gt, BE)
    node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_amcl, LATCH)
    node.create_subscription(Contacts, "/bumper_left/contact", on_bump("L"), BE)
    node.create_subscription(Contacts, "/bumper_right/contact", on_bump("R"), BE)
    node.create_subscription(Twist, "/cmd_vel", lambda m: w(["cmd", time.monotonic(), sim[0], round(m.linear.x, 4), round(m.angular.z, 4)]), REL)
    node.create_subscription(Odometry, "/odom", on_odom, BE)
    node.create_subscription(Log, "/rosout", on_log, QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                                                                 history=HistoryPolicy.KEEP_LAST, depth=1000))
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    end = time.monotonic() + a.seconds
    while rclpy.ok() and time.monotonic() < end:    # rclpy's SIGINT/SIGTERM handler shuts the context down
        time.sleep(0.5)
    with lock:
        f.close()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
