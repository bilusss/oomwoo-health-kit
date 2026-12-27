"""Send N random reachable goals to Nav2 one after another; log how each ended, from ground truth."""
import argparse, json, math, sys, time
import numpy as np, rclpy, yaml
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from ros_gz_interfaces.msg import Contacts

ap = argparse.ArgumentParser()
ap.add_argument('--seed', type=int); ap.add_argument('--n', type=int); ap.add_argument('--out')
ap.add_argument('--clear', type=float, default=0.30)
a = ap.parse_args()
rclpy.init()
n = Node('goal_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
S = {'map': None, 'pose': None, 'bump': 0}
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/map', lambda m: S.__setitem__('map', m), q)
n.create_subscription(PoseStamped, '/ground_truth/pose', lambda m: S.__setitem__('pose', (m.pose.position.x, m.pose.position.y)), 10)
def bump(m):
    if any('ground' not in c.collision1.name + c.collision2.name for c in m.contacts): S['bump'] += 1
for s in ('left', 'right'): n.create_subscription(Contacts, f'/bumper_{s}/contact', bump, 10)
nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')
now = lambda: n.get_clock().now().nanoseconds * 1e-9
t0 = time.time()
while S['map'] is None or S['pose'] is None or not nav.server_is_ready():
    rclpy.spin_once(n, timeout_sec=0.5)
    if time.time() - t0 > 300: print('not ready', S['pose']); sys.exit(4)
e = time.time() + 15
while time.time() < e: rclpy.spin_once(n, timeout_sec=0.1)
m = S['map']; r = m.info.resolution; ox, oy = m.info.origin.position.x, m.info.origin.position.y
g = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
occ = np.argwhere((g >= 50) | (g < 0)); free = (g >= 0) & (g < 50)
def clearance(x, y):
    d = np.hypot((occ[:, 1] + .5) * r + ox - x, (occ[:, 0] + .5) * r + oy - y); return float(d.min())
# cells whose centre keeps the robot radius from every obstacle, connected to the start, on a 0.05 m grid
ys, xs = np.nonzero(free); ok = np.zeros_like(free)
for y, x in zip(ys, xs):
    if clearance((x + .5) * r + ox, (y + .5) * r + oy) >= 0.20: ok[y, x] = True
sy, sx = int((S['pose'][1] - oy) / r), int((S['pose'][0] - ox) / r)
seen = np.zeros_like(ok); st = [(sy, sx)]; seen[sy, sx] = True
while st:
    y, x = st.pop()
    for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        v, u = y + dy, x + dx
        if 0 <= v < ok.shape[0] and 0 <= u < ok.shape[1] and ok[v, u] and not seen[v, u]: seen[v, u] = True; st.append((v, u))
cand = [(x, y) for y, x in np.argwhere(seen) if clearance((x + .5) * r + ox, (y + .5) * r + oy) >= a.clear]
rng = np.random.default_rng(a.seed)
print(f'{len(cand)} candidate goal cells, reachable at 0.20 m clearance {int(seen.sum())}', flush=True)
out = []; last = S['pose']
for k in range(a.n):
    for _ in range(200):
        cx, cy = cand[rng.integers(len(cand))]; gx, gy = (cx + .5) * r + ox, (cy + .5) * r + oy
        if math.hypot(gx - last[0], gy - last[1]) > 0.8: break
    last = (gx, gy)
    goal = NavigateToPose.Goal(); goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
    yaw = rng.uniform(-math.pi, math.pi); goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    p0, b0, s0 = S['pose'], S['bump'], now()
    f = nav.send_goal_async(goal); rclpy.spin_until_future_complete(n, f, timeout_sec=20)
    h = f.result(); status = None
    if h and h.accepted:
        rf = h.get_result_async()
        while not rf.done() and now() - s0 < 120: rclpy.spin_once(n, timeout_sec=0.2)
        if rf.done(): status = rf.result().status
        else: h.cancel_goal_async()
    e = time.time() + 0.5
    while time.time() < e: rclpy.spin_once(n, timeout_sec=0.05)
    p1 = S['pose']
    row = dict(k=k, goal=[round(gx, 2), round(gy, 2)], goal_clear=round(clearance(gx, gy), 2), start=[round(v, 3) for v in p0], end=[round(v, 3) for v in p1],
               status={4: 'reached', 6: 'aborted', 5: 'canceled', None: 'timeout'}.get(status, status), sim_s=round(now() - s0, 1),
               moved=round(math.hypot(p1[0] - p0[0], p1[1] - p0[1]), 2), err=round(math.hypot(p1[0] - gx, p1[1] - gy), 2),
               end_clear=round(clearance(*p1), 3), bumps=S['bump'] - b0)
    out.append(row); print(json.dumps(row), flush=True)
    json.dump(out, open(a.out, 'w'))
