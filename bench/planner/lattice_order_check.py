import sys
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, '.')
import plan_bench as pb


def plan(mod, free, lattice, long_axis, res=0.05):
    logs = []
    info = SimpleNamespace(resolution=res, width=free.shape[1], height=free.shape[0],
                           origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)))
    ys, xs = np.nonzero(free)
    stub = SimpleNamespace(
        map_msg=SimpleNamespace(info=info), free_mask=free,
        robot_xy=((xs[0] + 0.5) * res, (ys[0] + 0.5) * res),
        cleaning_radius=0.2, row_overlap=0.0, min_segment_len=0.2, row_substep_m=0.4,
        long_axis_sweep=long_axis, row_lattice=lattice, global_frame='map',
        get_logger=lambda: SimpleNamespace(info=logs.append, warn=logs.append))
    poses = mod.CoveragePlanner._plan_waypoints(stub)
    return [(p.pose.position.x, p.pose.position.y) for p in poses], stub.reachable_mask


def cell_order(mod, wps, reach, res=0.05, step=8):
    cells = [c for c in mod._decompose_cells(reach) if max(len(c), max(b - a + 1 for _, a, b in c)) > step]
    lab = -np.ones(reach.shape, int)
    for i, c in enumerate(cells):
        for r, a, b in c:
            lab[r, a:b + 1] = i
    seen = []
    for x, y in wps:
        k = int(lab[int(y / res), int(x / res)])
        if k not in seen:
            seen.append(k)
    return seen


def room(seed):
    rng = np.random.default_rng(seed)
    free = np.zeros((48, 48), dtype=bool)
    free[1:47, 1:47] = True
    for _ in range(rng.integers(3, 8)):
        h, w = rng.integers(2, 12, size=2)
        r, c = rng.integers(3, 44 - h), rng.integers(3, 44 - w)
        free[r:r + h, c:c + w] = False
    return free


if __name__ == '__main__':
  for name in sys.argv[1:]:
    mod = pb.load_planner(name)
    bad_new, bad_order, n = 0, 0, 0
    for seed in range(60):
        free = room(seed)
        for la in (False, True):
            w0, reach = plan(mod, free, False, la)
            w1, _ = plan(mod, free, True, la)
            o0, o1 = cell_order(mod, w0, reach), cell_order(mod, w1, reach)
            n += 1
            if not set(o1) <= set(o0):
                bad_new += 1
            elif o1 != [k for k in o0 if k in o1]:
                bad_order += 1
    print(name.split('/')[-1], 'cases', n, 'new cells', bad_new, 'other order', bad_order)
