#!/usr/bin/env python3
"""Independent re-check of the M10d numbers (reads raw data only)."""
import datetime
import json
import re
import statistics
import sys

RES = sys.argv[1]
LABELS = {
    "baseline": [("1", "m10_A", "m10_trace_A.jsonl"), ("1", "m10_A2_soak", "m10_trace_A2_1.jsonl"), ("2", "m10_A2_soak", "m10_trace_A2_2.jsonl")],
    "B": [("1", "m10_B_soak", "m10_trace_B.jsonl")],
    "C": [("2", "m10_C_soak", "m10_trace_C.jsonl")],
    "D": [("1", "m10_D_soak", "m10_trace_D.jsonl")],
    "E": [("2", "m10_E_soak", "m10_trace_E.jsonl")],
}


def recs(inst):
    return [json.loads(l) for l in open(f"{RES}/{inst}/sessions.jsonl") if l.strip()]


def split(path):
    out, cur, last = [], [], None
    for ln in open(path):
        if not ln.strip():
            continue
        r = json.loads(ln)
        if r[2] <= 0:
            continue
        if last is not None and r[2] < last - 1.0:
            out.append(cur)
            cur = []
        last = r[2]
        cur.append(r)
    if cur:
        out.append(cur)
    return out


def nzc(r):
    return abs(r[3]) >= 0.01 or abs(r[4]) >= 0.01


def odom_path(rows):
    od = [r for r in rows if r[0] == "odom"]
    return sum(abs(a[3]) * (b[2] - a[2]) for a, b in zip(od, od[1:]) if 0 < b[2] - a[2] < 1.0)


def ts(s):
    return datetime.datetime.fromisoformat(s).timestamp()


BN = re.compile(r"\[(\d{10}\.\d+)\] \[([a-z_]+)\]: (.*)")

print("== validity and alignment")
data = {}
for cond, parts in LABELS.items():
    allv = []
    for inst, label, tr in parts:
        rr = [r for r in recs(inst) if r["label"] == label]
        tsess = split(f"{RES}/{inst}/{tr}")
        spans = [round(s[-1][2] - s[0][2]) for s in tsess]
        print(cond, inst, label, "records", len(rr), "valid", sum(r["valid"] for r in rr), "trace sessions spans", spans)
        longs = [s for s in tsess if s[-1][2] - s[0][2] > 200]
        for r, rows in zip(rr, longs):
            # alignment: record distance vs trace odom path, record wall start vs trace first wall? trace wall is host monotonic
            print("   rec", r["session"], "valid", r["valid"], "dist", r.get("distance_m"), "trace odom path", round(odom_path(rows), 1),
                  "sim_s", r.get("sim_s"), "stops", len(r.get("soft_stops") or []),
                  "" if r["valid"] else {k: v for k, v in (r.get("checks") or {}).items() if v is False or (isinstance(v, dict) and v.get("ok") is False)})
            allv.append((inst, r, rows))
    data[cond] = allv

print("\n== per condition")
for cond, ss in data.items():
    v = [(i, r, rows) for i, r, rows in ss if r["valid"]]
    stops = sum(len(r.get("soft_stops") or []) for _, r, _ in v)
    km = sum(r["distance_m"] for _, r, _ in v) / 1000
    act = sum((lambda t: t[-1] - t[0])([x[2] for x in rows if x[0] == "cmd" and nzc(x)]) for _, _, rows in v) / 3600
    print(cond, "valid", len(v), "stops", stops, "per sess", round(stops / len(v), 2), "km", round(km, 3), "per km", round(stops / km, 1),
          "trace h", round(act, 2), "per trace h", round(stops / act, 1), "m/session", round(km * 1000 / len(v), 1))

print("\n== zeros after motion that start a silence >= 0.5 s: signed and |v| odom")
for cond in ("B", "D", "E", "baseline"):
    out = []
    for inst, r, rows in data[cond]:
        if not r["valid"]:
            continue
        cm = [(k, x) for k, x in enumerate(rows) if x[0] == "cmd"]
        for j in range(1, len(cm) - 1):
            (ia, a), (ib, b), (_, c) = cm[j - 1], cm[j], cm[j + 1]
            if nzc(a) and not nzc(b) and c[2] - b[2] >= 0.5:
                od = [x for x in rows[ib:] if x[0] == "odom"]
                def at(t):
                    for x in od:
                        if x[2] >= t:
                            return x[3], x[4]
                    return None
                # full odom over the next 0.5 s
                win = [x for x in od if b[2] + 0.2 <= x[2] <= b[2] + 0.6]
                out.append((round(b[2] - a[2], 3), a[3], a[4], at(b[2]), at(b[2] + 0.25), at(b[2] + 0.5),
                            max([abs(x[3]) for x in win] or [None]), round(c[2] - b[2], 2)))
    print(cond, "n", len(out))
    if cond in ("D",):
        for o in out:
            print("   since nz", o[0], "last nz cmd v/w", o[1], o[2], "odom@0", o[3], "@.25", o[4], "@.5", o[5], "max|v| .2-.6", o[6], "silence", o[7])
    else:
        print("   max |v| at +0.25:", max(abs(o[4][0]) for o in out if o[4]), " at +0.5:", max(abs(o[5][0]) for o in out if o[5]),
              " min signed @.5:", min(o[5][0] for o in out if o[5]))

print("\n== silences >= 0.5 s after a NON-ZERO command (signed odom at +0.5)")
for cond in ("baseline", "B", "C", "D", "E"):
    vals = []
    for inst, r, rows in data[cond]:
        if not r["valid"]:
            continue
        cm = [(k, x) for k, x in enumerate(rows) if x[0] == "cmd"]
        for j in range(1, len(cm)):
            (ia, a), (ib, b) = cm[j - 1], cm[j]
            g = b[2] - a[2]
            if 0.5 <= g < 10 and nzc(a):
                od = next((x for x in rows[ia:] if x[0] == "odom" and x[2] >= a[2] + 0.5), None)
                vals.append((round(g, 3), a[3], od[3] if od else None))
    if vals:
        g = [x[0] for x in vals]
        print(cond, "n", len(vals), "gap min/med/max", min(g), statistics.median(g), max(g),
              "odom@.5 signed min", min(x[2] for x in vals if x[2] is not None), "med", statistics.median([x[2] for x in vals if x[2] is not None]),
              "last cmd v set", sorted(set(x[1] for x in vals))[:12])
    else:
        print(cond, "n 0")

print("\n== soft stop context, independent: next cmd after the stop (host mono), BN offsets")
for cond in ("B", "E", "baseline"):
    rows_out = []
    for inst, r, rows in data[cond]:
        if not r["valid"]:
            continue
        bn = []
        for line in open(f"{RES}/{inst}/{r['stack_log']}", errors="replace"):
            m = BN.search(line)
            if m and "begin navigating" in m.group(3).lower():
                bn.append(float(m.group(1)))
        cmds = [x for x in rows if x[0] == "cmd"]
        for s in r.get("soft_stops") or []:
            t = ts(s["wall"])
            st = s["standin_stamp_steady_s"]
            prior = [c for c in cmds if c[1] <= st]
            after = [c for c in cmds if c[1] > st]
            last = prior[-1] if prior else None
            nxt = after[0] if after else None
            near = sorted(round(e - t, 3) for e in bn if t - 1.5 <= e <= t + 0.2)
            # odom at stop: last odom row with mono <= st
            od = [x for x in rows if x[0] == "odom" and x[1] <= st]
            rows_out.append(dict(sim=s.get("sim_s"), age=round(st - last[1], 3) if last else None, last_v=last[3] if last else None,
                                 last_w=last[4] if last else None,
                                 nxt_dt=round(nxt[1] - st, 3) if nxt else None, nxt_v=nxt[3] if nxt else None, nxt_w=nxt[4] if nxt else None,
                                 near=near, odom=od[-1][3] if od else None,
                                 blame=(s.get("aggregator_stack_at_event") or {}).get("state")))
    after_only = [x for x in rows_out if x["near"] and min(x["near"]) >= 0]
    before = [x for x in rows_out if x["near"] and min(x["near"]) < 0]
    none = [x for x in rows_out if not x["near"]]
    print(cond, "stops", len(rows_out), "BN after only", len(after_only), "BN before (any)", len(before), "none", len(none))
    for name, sel in (("after", after_only), ("before", before)):
        if not sel:
            continue
        print("  ", name, "BN offsets range", min(min(x["near"]) for x in sel), max(max(x["near"]) for x in sel),
              "age", min(x["age"] for x in sel), max(x["age"] for x in sel),
              "last_v", min(x["last_v"] for x in sel), max(x["last_v"] for x in sel),
              "next dt", min(x["nxt_dt"] for x in sel if x["nxt_dt"] is not None), max(x["nxt_dt"] for x in sel if x["nxt_dt"] is not None),
              "next is zero", sum(1 for x in sel if x["nxt_v"] == 0 and x["nxt_w"] == 0), "of", len(sel),
              "odom at stop min/max", min(x["odom"] for x in sel), max(x["odom"] for x in sel),
              "odom>=0.34:", sum(1 for x in sel if x["odom"] >= 0.34),
              "sim range", min(x["sim"] for x in sel), max(x["sim"] for x in sel))
    if cond == "E":
        print("   none: last cmd zero", sum(1 for x in none if x["last_v"] == 0 and x["last_w"] == 0), "ages", sorted(x["age"] for x in none)[:5], "...", sorted(x["age"] for x in none)[-3:])
