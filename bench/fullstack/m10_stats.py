#!/usr/bin/env python3
"""M10: command-period and coverage statistics from m10_trace.py files (ROS-free).

  python3 m10_stats.py TRACE.jsonl... [--json]

A trace file may span several sessions: the stack restarts /clock at 0, so a backward step of more than 1 s of sim time starts a new session.
Rows with sim <= 0 (before the first /clock sample) are dropped.

Per session:
 - the planner's driving phase = the non-zero /cmd_vel messages (|lin| >= 0.01 m/s or |ang| >= 0.01 rad/s). `gap_nonzero` = the time between two CONSECUTIVE
   non-zero messages that are less than 3 s apart (a longer gap is a stop or a Nav2 transit, not the command period), in sim seconds (receipt time) and in
   host wall seconds. This is the quantity drive_supervision's `cmd_max_age_s` is compared with ("a fresh non-zero command"). `gap_any` = the same over all
   /cmd_vel messages (zero commands included; at rest other writers publish too).
 - coverage: the ratio at the last sample, the first sim time at which the ratio is >= 0.90 (`t90`), and the time from the first non-zero command of the
   session (`t0`) to it. `t90` is None when 0.90 was never reached in the window.
"""

import json
import math
import sys

NONZERO_V, NONZERO_W = 0.01, 0.01
MAX_PERIOD_S = 3.0
BACKWARD_S = 1.0


def pct(xs, q):
    """Nearest-rank percentile (q in 0..100) of a non-empty list."""
    xs = sorted(xs)
    return xs[max(0, min(len(xs) - 1, math.ceil(q / 100.0 * len(xs)) - 1))]


def sessions(path):
    """List of row lists, one per session of the trace file (cut at backward steps of the sim clock)."""
    out, cur, last = [], [], None
    for ln in open(path):
        if not ln.strip():
            continue
        r = json.loads(ln)
        if r[2] <= 0:
            continue
        if last is not None and r[2] < last - BACKWARD_S:
            out.append(cur)
            cur = []
        last = r[2]
        cur.append(r)
    if cur:
        out.append(cur)
    return out


def summary(xs):
    if not xs:
        return None
    return {"n": len(xs), "p50": round(pct(xs, 50), 4), "p95": round(pct(xs, 95), 4), "p99": round(pct(xs, 99), 4), "max": round(max(xs), 4)}


def gaps(rows, idx, nonzero_only):
    """Gaps between consecutive cmd rows (column idx: 1 = wall, 2 = sim), only those below MAX_PERIOD_S."""
    prev, out = None, []
    for r in rows:
        if r[0] != "cmd":
            continue
        nz = abs(r[3]) >= NONZERO_V or abs(r[4]) >= NONZERO_W
        if nonzero_only and not nz:
            prev = None      # a zero command breaks the "consecutive non-zero" chain
            continue
        if prev is not None and r[idx] - prev < MAX_PERIOD_S:
            out.append(r[idx] - prev)
        prev = r[idx]
    return out


def analyse_session(rows):
    cmds = [r for r in rows if r[0] == "cmd"]
    ratios = [r for r in rows if r[0] == "ratio"]
    nz = [r for r in cmds if abs(r[3]) >= NONZERO_V or abs(r[4]) >= NONZERO_W]
    t0 = nz[0][2] if nz else None
    t90 = next((r[2] for r in ratios if r[3] >= 0.90), None)
    sim_span = (rows[-1][2] - rows[0][2]) if rows else 0.0
    wall_span = (rows[-1][1] - rows[0][1]) if rows else 0.0
    return {
        "sim_span_s": round(sim_span, 1), "rtf_trace": round(sim_span / wall_span, 3) if wall_span > 0 else None,
        "cmd_msgs": len(cmds), "cmd_nonzero_msgs": len(nz),
        "gap_nonzero_sim": summary(gaps(rows, 2, True)), "gap_nonzero_wall": summary(gaps(rows, 1, True)),
        "gap_any_sim": summary(gaps(rows, 2, False)),
        "ratio_end": ratios[-1][3] if ratios else None, "t0_sim": t0, "t90_sim": t90,
        "t90_after_t0_s": round(t90 - t0, 1) if t90 is not None and t0 is not None else None,
    }


def pooled(path):
    """Pool the gaps of all sessions of a file: (nonzero sim gaps, nonzero wall gaps, any sim gaps)."""
    a, b, c = [], [], []
    for rows in sessions(path):
        a += gaps(rows, 2, True)
        b += gaps(rows, 1, True)
        c += gaps(rows, 2, False)
    return a, b, c


def main():
    paths = [p for p in sys.argv[1:] if not p.startswith("--")]
    res = {}
    for p in paths:
        res[p] = [analyse_session(r) for r in sessions(p)]
        a, b, c = pooled(p)
        res[p + "#pooled"] = {"gap_nonzero_sim": summary(a), "gap_nonzero_wall": summary(b), "gap_any_sim": summary(c)}
    if "--json" in sys.argv:
        print(json.dumps(res, indent=1))
        return
    for p in paths:
        print(p)
        for i, s in enumerate(res[p], 1):
            print(f"  session {i}: sim {s['sim_span_s']} s (trace RTF {s['rtf_trace']}), cmd {s['cmd_msgs']} (non-zero {s['cmd_nonzero_msgs']}), "
                  f"nonzero gap sim {s['gap_nonzero_sim']}, ratio_end {s['ratio_end']}, t90 after first motion {s['t90_after_t0_s']} s")
        print(f"  pooled: {res[p + '#pooled']}")


if __name__ == "__main__":
    main()
