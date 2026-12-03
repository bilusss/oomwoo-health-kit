"""Where do runs leave the floor uncleaned? Miss frequency per map cell from the ground-truth trace, per arm.

Run from the kit root: uv run --no-project --with numpy --with matplotlib python bench/fullstack/miss_runs.py SUB LABEL \
    MAP_YAML OUT_PNG [name1,name2] [--only-below 0.90]
results/fullstack/SUB/<inst>/LABEL/run*/trace.jsonl ('gt' rows: wall, sim t, x, y, yaw). The cleanable set and the
stamping follow coverage_meter_node (4-connected flood fill from the start, robot radius 3 cells, cleaning radius
4 cells, edge margin 3 cells, 0.05 m map). Per arm: a map of the share of runs that never covered each cleanable cell
(from the coverage plan to the end of the trace), and the cells most often missed.
"""
import glob
import json
import re
import sys

import numpy as np


def read_map(yaml_path):
    meta = {}
    for line in open(yaml_path):
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    img_path = yaml_path.rsplit('/', 1)[0] + '/' + meta['image']
    raw = open(img_path, 'rb').read()
    parts = raw.split(b'\n', 3)
    w, h = map(int, parts[1].split())
    img = np.frombuffer(parts[3][:w * h], np.uint8).reshape(h, w)[::-1]
    origin = [float(x) for x in meta['origin'].strip('[]').split(',')[:2]]
    free = img >= 250
    return free, float(meta['resolution']), origin


def dilate4(m, r):
    out = m.copy()
    for _ in range(r):
        n = out.copy()
        n[1:, :] |= out[:-1, :]
        n[:-1, :] |= out[1:, :]
        n[:, 1:] |= out[:, :-1]
        n[:, :-1] |= out[:, 1:]
        out = n
    return out


def flood4(free, start):
    out = np.zeros_like(free)
    stack = [start]
    out[start] = True
    while stack:
        y, x = stack.pop()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ny, nx = y + dy, x + dx
            if 0 <= ny < free.shape[0] and 0 <= nx < free.shape[1] and free[ny, nx] and not out[ny, nx]:
                out[ny, nx] = True
                stack.append((ny, nx))
    return out


def run_mask(trace, free, res, origin, reach_cache):
    rows = [json.loads(line) for line in open(trace)]
    plan = next((r for r in rows if r[0] == 'log' and r[3].endswith('coverage_planner') and 'coverage plan:' in r[5]),
                None)
    gts = [r for r in rows if r[0] == 'gt']
    if plan is None or not gts:
        return None, None
    t0 = plan[2]
    cx, cy = int((gts[0][3] - origin[0]) / res), int((gts[0][4] - origin[1]) / res)
    if 'clean' not in reach_cache:
        reach = flood4(free, (cy, cx))
        driv = reach & ~dilate4(~free, 3)
        clean = dilate4(driv, 4) & reach & ~dilate4(~free, 3)
        reach_cache['clean'] = clean
    clean = reach_cache['clean']
    cov = np.zeros_like(free)
    yy, xx = np.mgrid[-4:5, -4:5]
    disk = yy ** 2 + xx ** 2 <= 16
    prev = None
    for r in gts:
        if r[2] < t0:
            continue
        p = np.array([r[3], r[4]])
        pts = [p] if prev is None or np.linalg.norm(p - prev) > 0.5 else [
            prev + (p - prev) * k / max(1, int(np.linalg.norm(p - prev) / 0.05)) for k in
            range(1, max(1, int(np.linalg.norm(p - prev) / 0.05)) + 1)]
        for q in pts:
            x, y = int((q[0] - origin[0]) / res), int((q[1] - origin[1]) / res)
            if 4 <= x < free.shape[1] - 4 and 4 <= y < free.shape[0] - 4:
                cov[y - 4:y + 5, x - 4:x + 5] |= disk
        prev = p
    return cov & clean, clean


def main():
    sub, label, map_yaml, out = sys.argv[1:5]
    names = dict(zip(('1', '2'), sys.argv[5].split(','))) if len(sys.argv) > 5 and not sys.argv[5].startswith('--') \
        else {'1': 'inst1', '2': 'inst2'}
    below = float(sys.argv[sys.argv.index('--only-below') + 1]) if '--only-below' in sys.argv else 2.0
    free, res, origin = read_map(map_yaml)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, len(names), figsize=(7 * len(names), 6.5))
    cache = {}
    for ax, (inst, name) in zip(np.atleast_1d(axs), names.items()):
        miss, n = None, 0
        for d in sorted(glob.glob(f'results/fullstack/{sub}/{inst}/{label}/run*'),
                        key=lambda s: int(re.search(r'run(\d+)', s).group(1))):
            try:
                rep = json.load(open(d + '/report.json'))
            except (OSError, ValueError):
                continue
            if (rep.get('coverage') or 0) < 0.1 or rep.get('coverage', 1) >= below:
                continue
            cov, clean = run_mask(d + '/trace.jsonl', free, res, origin, cache)
            if cov is None:
                continue
            m = clean & ~cov
            miss = m.astype(float) if miss is None else miss + m
            n += 1
        if not n:
            continue
        frac = miss / n
        clean = cache['clean']
        img = np.where(clean, frac, np.nan)
        ax.imshow(np.where(free, 1.0, 0.75), cmap='gray', vmin=0, vmax=1, origin='lower',
                  extent=(origin[0], origin[0] + free.shape[1] * res, origin[1], origin[1] + free.shape[0] * res))
        im = ax.imshow(img, cmap='magma_r', vmin=0, vmax=1, origin='lower', alpha=0.9,
                       extent=(origin[0], origin[0] + free.shape[1] * res, origin[1], origin[1] + free.shape[0] * res))
        tot = clean.sum()
        ax.set_title(f'{name}: {n} runs, mean missed {miss.sum() / n / tot:.3f} of {tot * res * res:.1f} m2')
        fig.colorbar(im, ax=ax, fraction=0.04, label='share of runs that never cleaned the cell')
        often = (frac >= 0.5) & clean
        print(f'{name}: {n} runs; cells missed in >= half the runs: {often.sum()} ({often.sum() * res * res:.2f} m2); '
              f'mean missed share {miss.sum() / n / tot:.3f}')
    fig.tight_layout()
    fig.savefig(out, dpi=90)


if __name__ == '__main__':
    main()
