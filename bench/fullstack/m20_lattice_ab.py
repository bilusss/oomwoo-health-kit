"""M20: map-wide pass lattice A/B summary.

Run from the kit root: python3 bench/fullstack/m20_lattice_ab.py
results/fullstack/m20/1 = lattice (oomwoo-ros2-tools coverage-row-lattice 23fe64d), m20/2 = jazzy 7ca8ef5, same labels
(lr_reactive, tr_reactive, lr_nav2, tr_nav2). Per build and label: runs, valid runs that moved, pass (coverage >= 0.90
and efficiency at 90 % >= 0.80), reached 90 %, coverage range, efficiency at 90 % (median, range), final efficiency
(median), plan waypoints, and medians per run of bumper contact s, escapes and skipped waypoints, plus sim time to 90 %.
Runs that never moved (job_never_started, coverage < 0.1) are listed as excluded.
"""
import glob
import json
import re
import statistics as st
import sys

BUILDS = {'1': 'lattice', '2': 'jazzy'}   # m20: lattice v1 23fe64d; m21: lattice v2 afb0aa6


def trace_stats(f):
    try:
        rows = [json.loads(line) for line in open(f)]
    except OSError:
        return None
    plan = next((r for r in rows if r[0] == 'log' and r[3].endswith('coverage_planner')
                 and 'coverage plan:' in r[5]), None)
    if plan is None:
        return None
    t0 = plan[2]
    n_wp = int(re.search(r'coverage plan: (\d+)', plan[5]).group(1))
    bins = {int(r[2] * 10) for r in rows if r[0] == 'bump' and r[2] >= t0}
    pl = [r for r in rows if r[0] == 'log' and r[3].endswith('coverage_planner')]
    esc = sum(1 for r in pl if 'bumper held' in r[5] or 'wedged' in r[5])
    skip = sum(1 for r in pl if 'unreachable after' in r[5] or 'stuck (reactive)' in r[5])
    return dict(contact=len(bins) / 10, esc=esc, skip=skip, wps=n_wp)


def med(v):
    return st.median(v) if v else float('nan')


def main():
    # python3 bench/fullstack/m20_lattice_ab.py [m20|m21]: m21 = lattice v2 (afb0aa6) on inst1, jazzy on inst2
    sub = sys.argv[1] if len(sys.argv) > 1 else 'm20'
    if len(sys.argv) > 2:      # M23: names for inst1,inst2, e.g. tactile,off
        names = sys.argv[2].split(',')
        BUILDS.clear()
        BUILDS.update(zip((str(i) for i in range(1, len(names) + 1)), names))
    labels = ('lr_reactive', 'lr_nav2', 'tr_reactive', 'tr_nav2', 'tl_reactive', 'tl_nav2')
    print(f'{"label":12s} {"build":8s} runs valid pass r90 {"coverage":13s} {"eff@90 med (range)":22s} '
          f'final med  wps  contact esc skip  t90 med')
    for lab in labels:
        for inst, build in BUILDS.items():
            ds = sorted(glob.glob(f'results/fullstack/{sub}/{inst}/{lab}/run*'),
                        key=lambda s: int(re.search(r'run(\d+)', s).group(1)))
            reps, excl = [], []
            for d in ds:
                try:
                    r = json.load(open(d + '/report.json'))
                except (OSError, ValueError):
                    excl.append((d, 'no report'))
                    continue
                if r.get('end_reason') == 'job_never_started' or (r.get('coverage') or 0) < 0.1 \
                        or not r.get('measurement_valid', True):
                    excl.append((d, r.get('end_reason')))
                    continue
                reps.append((d, r))
            if not ds:
                continue
            cov = [r['coverage'] for _, r in reps]
            e90 = [r.get('efficiency_at_target') for _, r in reps if r.get('efficiency_at_target') is not None]
            fin = [r.get('efficiency_final') for _, r in reps if r.get('efficiency_final') is not None]
            t90 = [r.get('time_to_target_s') for _, r in reps if r.get('time_to_target_s') is not None]
            passed = sum(1 for _, r in reps if r.get('pass'))
            ts = [trace_stats(d + '/trace.jsonl') for d, _ in reps]
            ts = [t for t in ts if t]
            rng = f'{min(cov):.3f}-{max(cov):.3f}' if cov else '-'
            erng = f'{med(e90):.3f} ({min(e90):.3f}-{max(e90):.3f})' if e90 else '-'
            print(f'{lab:12s} {build:8s} {len(ds):4d} {len(reps):5d} {passed:4d} {len(e90):3d} {rng:13s} {erng:22s} '
                  f'{med(fin):9.3f} {med([t["wps"] for t in ts]):4.0f} {med([t["contact"] for t in ts]):7.1f} '
                  f'{med([t["esc"] for t in ts]):3.0f} {med([t["skip"] for t in ts]):4.0f} {med(t90):8.0f}')
            for d, why in excl:
                print(f'    excluded {d}: {why}')


if __name__ == '__main__':
    main()
