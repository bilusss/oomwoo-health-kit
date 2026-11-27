#!/usr/bin/env python3
"""M10d: per-condition comparison with event-independent normalisations (records + m10_trace files).

  python3 bench/fullstack/m10d_stats.py [RESULTS_DIR]        (default results/fullstack/m10)

Conditions (soak sessions, record file `{inst}/sessions.jsonl` joined with the long sessions of `{inst}/m10_trace_*.jsonl` in order):
  baseline = A (1 x 700 s) + A2 (10 x 600 s), 5 Hz, no fix;  B = 20 Hz, no fix;  C = 5 Hz, window 0.60 s;  D = 20 Hz + hand-off fix;  E = 5 Hz + fix;
  F = 20 Hz + fix v2 (waypoint-reached zero), G = 5 Hz + fix v2 (M10f, option A).
  H = 20 Hz + option B (same-tick waypoint advance, wedge-escape zero), I = 5 Hz + option B (M10h).
Per condition: valid sessions, soft stops, per session, per km (distance_m, odometry path), per active hour two ways:
  summarize.py's active_seconds (ends at the LAST motion EVENT: biased low when there are few events, i.e. for D) and the trace-based one
  (first to last non-zero /cmd_vel of the session, sim seconds: independent of events). Also coverage (ratio_end, t90 after first motion), route complete.
Hand-off check: every /cmd_vel silence >= 0.5 s sim is classed by its last command (non-zero = the base rolls on a stale setpoint, zero = zeroed);
  odometry speed 0.5 s after that last command is reported. Soft-stop context (E and the others): command age at the stop (stop's
  standin_stamp_steady_s minus the last /cmd_vel row, host monotonic), last command zero or not, Nav2 "Begin navigating" within -1.5..+1.0 s in the stack log, or the next /cmd_vel within +1.0 s is zero.
"""
import collections
import datetime
import json
import os
import re
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import m10_stats as ms      # noqa: E402
import summarize as sm      # noqa: E402

# condition -> list of (instance, record label, trace file)
CONDS = {
    "baseline": [("1", "m10_A", "m10_trace_A.jsonl"), ("1", "m10_A2_soak", "m10_trace_A2_1.jsonl"), ("2", "m10_A2_soak", "m10_trace_A2_2.jsonl")],
    "B": [("1", "m10_B_soak", "m10_trace_B.jsonl")],
    "C": [("2", "m10_C_soak", "m10_trace_C.jsonl")],
    "D": [("1", "m10_D_soak", "m10_trace_D.jsonl")],
    "E": [("2", "m10_E_soak", "m10_trace_E.jsonl")],
    "F": [("1", "m10_F_soak", "m10_trace_F.jsonl")],
    "G": [("2", "m10_G_soak", "m10_trace_G.jsonl")],
    "H": [("1", "m10_H_soak", "m10_trace_H.jsonl")],
    "I": [("2", "m10_I_soak", "m10_trace_I.jsonl")],
    "J": [("2", "m10_J_soak", "m10_trace_J.jsonl")],
    "K": [("1", "m10_K_soak", "m10_trace_K.jsonl")],
}
LONG_S = 200.0
GAP_S = 0.5
NZ = 0.01
HANDOFF_AFTER_S = 1.0   # a stop is a hand-off when 'Begin navigating' is within -1.5..+1.0 s or the next /cmd_vel after it (within +1.0 s) is zero
BEGIN = re.compile(r"\[(\d{10}\.\d+)\] \[([a-z_]+)\]: (.{0,80})")


def load(res):
    out = {}
    for cond, parts in CONDS.items():
        if not all(os.path.exists(f"{res}/{inst}/{tr}") for inst, _, tr in parts):
            continue    # condition not run (yet)
        sess = []
        for inst, label, tr in parts:
            recs = [json.loads(ln) for ln in open(f"{res}/{inst}/sessions.jsonl") if ln.strip()]
            recs = [r for r in recs if r["label"] == label]
            longs = [s for s in ms.sessions(f"{res}/{inst}/{tr}") if s[-1][2] - s[0][2] > LONG_S][:len(recs)]
            assert len(longs) == len(recs), (cond, label, len(longs), len(recs))
            for r, rows in zip(recs, longs):
                sess.append((inst, r, rows))
        out[cond] = sess
    return out


def nz(r):
    return abs(r[3]) >= NZ or abs(r[4]) >= NZ


def active_trace(rows):
    t = [r[2] for r in rows if r[0] == "cmd" and nz(r)]
    return (t[-1] - t[0]) if t else 0.0


def odom_at(rows, i0, t):
    """|v| of the first odom row at sim >= t (searching forward from index i0)."""
    for r in rows[i0:]:
        if r[0] == "odom" and r[2] >= t:
            return abs(r[3])
    return None


def silences(rows):
    """[(last_cmd_nonzero, gap_s, odom_v_at_0.5s)] for every /cmd_vel gap >= GAP_S (sim) and < 10 s."""
    out, prev = [], None
    for i, r in enumerate(rows):
        if r[0] != "cmd":
            continue
        if prev is not None and GAP_S <= r[2] - prev[1][2] < 10.0:
            out.append((nz(prev[1]), r[2] - prev[1][2], odom_at(rows, prev[0], prev[1][2] + 0.5)))
        prev = (i, r)
    return out


def zero_after_motion(rows):
    """Zero /cmd_vel that follows a non-zero one and starts a silence >= 0.5 s (a stop or a hand-off): odom |v| at the zero, +0.25 s, +0.5 s,
    and the time since the last non-zero command."""
    cmds = [(i, r) for i, r in enumerate(rows) if r[0] == "cmd"]
    out = []
    for k in range(1, len(cmds) - 1):
        (i0, a), (i1, b), (_, c) = cmds[k - 1], cmds[k], cmds[k + 1]
        if nz(a) and not nz(b) and c[2] - b[2] >= GAP_S:
            out.append((b[2] - a[2], odom_at(rows, i1, b[2]), odom_at(rows, i1, b[2] + 0.25), odom_at(rows, i1, b[2] + 0.5)))
    return out


def med(xs):
    xs = [x for x in xs if x is not None]
    return round(statistics.median(xs), 3) if xs else None


def stop_ctx(res, inst, rec, rows):
    """Context of every soft stop of a session."""
    ev = []
    path = f"{res}/{inst}/{rec['stack_log']}"
    if os.path.exists(path):
        for line in open(path, errors="replace"):
            m = BEGIN.search(line)
            if m and "begin navigating" in m.group(3).lower():
                ev.append(float(m.group(1)))
    cmds = [r for r in rows if r[0] == "cmd"]
    out = []
    for s in rec.get("soft_stops") or []:
        t = datetime.datetime.fromisoformat(s["wall"]).timestamp()
        near = [e - t for e in ev if t - 1.5 <= e <= t + HANDOFF_AFTER_S]
        prior = [c for c in cmds if c[1] <= s["standin_stamp_steady_s"]]
        last = prior[-1] if prior else None
        nxt = next((c for c in cmds if c[1] > s["standin_stamp_steady_s"]), None)
        zero_next = nxt is not None and nxt[1] - s["standin_stamp_steady_s"] <= HANDOFF_AFTER_S and not nz(nxt)
        a = s.get("aggregator_stack_at_event") or {}
        blame = ",".join((a.get("stale_critical") or []) + (a.get("unhealthy_critical") or [])) or a.get("state")
        out.append({"age": (s["standin_stamp_steady_s"] - last[1]) if last else None, "last_nz": nz(last) if last else None,
                    "handoff": bool(near) or zero_next, "goal_after": bool(near) and min(near) >= 0.0 and all(x >= 0.0 for x in near), "zero_next": zero_next, "blame": blame, "sim": s["sim_s"]})
    return out


def main():
    res = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else "results/fullstack/m10"
    data = load(res)
    print("== per condition (valid sessions only; soak, 600-700 sim s)")
    hdr = ("cond", "valid/all", "stops", "/session", "km", "/km", "act_h(summ)", "/act_h(summ)", "act_h(trace)", "/act_h(trace)",
           "ratio_end med", "t90 n", "t90-t0 med", "complete", "last_nz med s")
    print(" | ".join(hdr))
    stopctx = {}
    sil = {}
    for cond, ss in data.items():
        v = [(i, r, rows) for i, r, rows in ss if r["valid"]]
        stops = sum(len(r.get("soft_stops") or []) for _, r, _ in v)
        km = sum(r.get("distance_m") or 0 for _, r, _ in v) / 1000
        hs = sum(sm.active_seconds(r) for _, r, _ in v) / 3600
        ht = sum(active_trace(rows) for _, _, rows in v) / 3600
        an = [ms.analyse_session(rows) for _, _, rows in v]
        t90 = [a["t90_after_t0_s"] for a in an if a["t90_after_t0_s"] is not None]
        comp = sum(1 for _, r, _ in v if any((g.get("planner") or {}).get("complete") for g in r.get("goals") or []))
        lastnz = [max([x[2] for x in rows if x[0] == "cmd" and nz(x)] or [0]) for _, _, rows in v]
        print(" | ".join(map(str, (cond, f"{len(v)}/{len(ss)}", stops, round(stops / len(v), 2), round(km, 3), round(stops / km, 1),
                                    round(hs, 2), round(stops / hs, 1), round(ht, 2), round(stops / ht, 1),
                                    med([a["ratio_end"] for a in an]), len(t90), med(t90), f"{comp}/{len(v)}", med(lastnz)))))
        sil[cond] = [x for _, _, rows in v for x in silences(rows)]
        stopctx[cond] = [c for i, r, rows in v for c in stop_ctx(res, i, r, rows)]
    print("\n== per-session active time (summarize.py vs trace), sim s")
    for cond, ss in data.items():
        print(cond, [(round(sm.active_seconds(r)), round(active_trace(rows))) for _, r, rows in ss if r["valid"]])
    print("\n== /cmd_vel silences >= 0.5 s (< 10 s), by the last command before them")
    for cond, xs in sil.items():
        for kind, flag in (("stale non-zero", True), ("zeroed", False)):
            sel = [x for x in xs if x[0] == flag]
            g = [x[1] for x in sel]
            print(f"{cond:9s} {kind:15s} n {len(sel):4d}  gap med {med(g)} max {round(max(g), 2) if g else None}  odom |v| at +0.5 s: med {med([x[2] for x in sel])} "
                  f"max {max([x[2] for x in sel if x[2] is not None] or [None])}")
    print("\n== zero /cmd_vel after motion that starts a silence >= 0.5 s: age of the last non-zero cmd, odom |v| at the zero / +0.25 s / +0.5 s")
    for cond, ss in data.items():
        z = [x for i, r, rows in ss if r["valid"] for x in zero_after_motion(rows)]
        if z:
            print(f"{cond:9s} n {len(z):4d}  since last non-zero med {med([x[0] for x in z])} max {round(max(x[0] for x in z), 2)}  odom med/max: "
                  + "  ".join(f"{med([x[k] for x in z])}/{max([x[k] for x in z if x[k] is not None] or [None])}" for k in (1, 2, 3)))
    print("\n== soft stop context (Nav2 'Begin navigating' within -1.5..+1.0 s or next /cmd_vel zero within +1.0 s; cmd age at the stop, host monotonic)")
    for cond, cs in stopctx.items():
        if not cs:
            print(cond, "no stops")
            continue
        ages = [c["age"] for c in cs]
        print(f"{cond:9s} stops {len(cs)}  hand-off context {sum(c['handoff'] for c in cs)}  none {sum(not c['handoff'] for c in cs)}  "
              f"blame {dict(collections.Counter(c['blame'] for c in cs))}")
        print(f"          cmd age med {med(ages)} min {round(min(a for a in ages if a is not None), 3)} max {round(max(a for a in ages if a is not None), 3)}; "
              f"last cmd non-zero {sum(bool(c['last_nz']) for c in cs)}, zero {sum(c['last_nz'] is False for c in cs)}")
        print(f"          hand-off context with 'Begin navigating' only AFTER the stop (0..+1.0 s): {sum(c['goal_after'] for c in cs)}; "
              f"last cmd of those non-zero {sum(bool(c['last_nz']) for c in cs if c['goal_after'])}")
        for h in (True, False):
            sel = [c["age"] for c in cs if c["handoff"] == h and c["age"] is not None]
            if sel:
                print(f"          {'hand-off' if h else 'no hand-off'}: n {len(sel)} age med {med(sel)} range {round(min(sel), 2)}-{round(max(sel), 2)}")


if __name__ == "__main__":
    main()
