"""M14-M18: escape and bumper-reflex A/B summary (reactive executor).

Run from the kit root: python3 bench/fullstack/m14_escape_ab.py
Groups the runs in results/fullstack/m14..m18 by build and prints, per group:
runs, runs that moved with a valid measurement, pass, reached 90 %, coverage,
efficiency at 90 % and final efficiency, plus medians per run of bumper contact
time (s, either bumper, after the plan starts), escapes (held-bumper peel-offs
and wedge escapes) and skipped waypoints (Nav2 gave up, or no reactive progress).
Runs that failed Nav2 bring-up (job_never_started, or coverage < 0.1) are listed
as excluded.
"""
import glob
import json
import re
import statistics as st

def load(specs):
    out=[]
    for res,lab in specs:
        for d in sorted(glob.glob(f"results/fullstack/{res}/*/{lab}/run*"), key=lambda s:int(re.search(r"run(\d+)",s).group(1))):
            try: out.append((d,json.load(open(d+"/report.json"))))
            except Exception: out.append((d,None))
    return out
def stats(f):
    rows=[json.loads(l) for l in open(f)]
    t0=next((r[2] for r in rows if r[0]=="log" and r[3].endswith("coverage_planner") and "coverage plan:" in r[5]),None)
    if t0 is None: return None
    bins={int(r[2]*10) for r in rows if r[0]=="bump" and r[2]>=t0}
    esc=sum(1 for r in rows if r[0]=="log" and r[3].endswith("coverage_planner") and ("bumper held" in r[5] or "wedged" in r[5]))
    skip=sum(1 for r in rows if r[0]=="log" and r[3].endswith("coverage_planner") and ("unreachable after" in r[5] or "stuck (reactive)" in r[5]))
    return len(bins)/10, esc, skip
groups={
 "tr base":[("m14","tr_reactive"),("m18","tr_reactive")],
 "tr both":[("m17","tr_both"),("m18","tr_both")],
 "lr base":[("m14","lr_reactive"),("m18","lr_reactive")],
 "lr both":[("m17","lr_both"),("m18","lr_both")],
 "lr back":[("m16","lr_back")],
 "lr reflex":[("m15","lr_reflex")],
}
for name,specs in groups.items():
    R=load(specs)
    bad=[(d.split('fullstack/')[1], (r['end_reason'],round(r['coverage'],3)) if r else 'noreport') for d,r in R if not r or not r['measurement_valid'] or r['coverage']<0.1]
    v=[(d,r) for d,r in R if r and r["measurement_valid"] and r["coverage"]>=0.1]
    cov=[r["coverage"] for _,r in v]; eat=[r["efficiency_at_target"] for _,r in v if r["target_crossed"]]; t=[r["time_to_target_s"] for _,r in v if r["target_crossed"]]
    S=[s for s in (stats(d+"/trace.jsonl") for d,_ in v) if s]
    c=[s[0] for s in S]; e=[s[1] for s in S]; k=[s[2] for s in S]
    print(f"{name:9s} runs {len(R)} moved&valid {len(v)} pass {sum(r['pass'] for _,r in v)} r90 {sum(r['target_crossed'] for _,r in v)} cov {min(cov):.3f}-{max(cov):.3f} med {st.median(cov):.3f} | eff@90 {min(eat):.3f}-{max(eat):.3f} med {st.median(eat):.3f} | t90 med {st.median(t):.0f} | effF med {st.median([r['efficiency_final'] for _,r in v]):.3f} | contact med {st.median(c):.0f} max {max(c):.0f} | esc med {st.median(e)} | skips med {st.median(k)} max {max(k)} | ends {[r['end_reason'] for _,r in v if r['end_reason']!='sweep_complete']} | excluded {bad}")
