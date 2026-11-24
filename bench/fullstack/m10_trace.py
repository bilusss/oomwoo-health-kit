#!/usr/bin/env python3
"""Raw trace for M10 (run inside an ohk-sim-<i> for the whole chain of sessions; the stack restarts /clock at 0 per session, m10_stats.py cuts there).

  python3 m10_trace.py --seconds 6000 --out /results/m10_trace_X.jsonl

One JSON line per message, flushed as it goes. t = host monotonic seconds at receipt, sim = the latest /clock value at receipt:
  ["cmd",   t, sim, lin_x, ang_z]    /cmd_vel (the last hop before the MCU stand-in: every writer; the reactive planner's own commands are the non-zero ones)
  ["ratio", t, sim, ratio]           /coverage_meter/ratio (ground-truth coverage, std_msgs/Float32)
  ["odom",  t, sim, v, w]            /odom twist, 10 Hz sub-sampled
Only volatile subscriptions; nothing here changes the graph (one more reader of /cmd_vel, as probe_trace.py).
"""

import argparse
import json
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float32

REL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=500)
BE = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=600.0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rclpy.init()
    node = Node("ohk_m10_trace")
    lock = threading.Lock()
    f = open(a.out, "w")
    sim = [0.0]

    def w(row):
        with lock:
            f.write(json.dumps(row, separators=(",", ":")) + "\n")
            f.flush()

    last_odom = [0.0]

    def on_odom(m):
        t = time.monotonic()
        if t - last_odom[0] >= 0.1:
            last_odom[0] = t
            w(["odom", t, sim[0], round(m.twist.twist.linear.x, 4), round(m.twist.twist.angular.z, 4)])

    node.create_subscription(Clock, "/clock", lambda m: sim.__setitem__(0, m.clock.sec + m.clock.nanosec / 1e9), BE)
    node.create_subscription(Twist, "/cmd_vel", lambda m: w(["cmd", time.monotonic(), sim[0], round(m.linear.x, 4), round(m.angular.z, 4)]), REL)
    node.create_subscription(Float32, "/coverage_meter/ratio", lambda m: w(["ratio", time.monotonic(), sim[0], round(float(m.data), 5)]), REL)
    node.create_subscription(Odometry, "/odom", on_odom, BE)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    time.sleep(a.seconds)
    with lock:
        f.close()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
