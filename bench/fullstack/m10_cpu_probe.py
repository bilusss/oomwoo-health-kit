"""M10: host-side CPU probe for the coverage planner (run.py's per-comm sampler misses it: the planner is stopped before the end sample).
Every 2 s records utime+stime of every process whose comm starts with 'coverage_pl', with its docker container id (from /proc/<pid>/cgroup).
Usage: python3 m10_cpu_probe.py OUT.jsonl            (runs until killed)
       python3 m10_cpu_probe.py --report OUT.jsonl   (per pid: container, lifetime in samples, CPU cores over [first+60 s, last])"""
import json, os, re, sys, time, collections, subprocess

TCK = os.sysconf("SC_CLK_TCK")


def sample():
    out = []
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            raw = open(f"/proc/{pid}/stat").read()
            comm = raw[raw.index("(") + 1: raw.rindex(")")]
            if not comm.startswith("coverage_pl"):
                continue
            f = raw[raw.rindex(")") + 2:].split()
            cg = open(f"/proc/{pid}/cgroup").read()
            m = re.search(r"docker[-/]([0-9a-f]{12})", cg)
            out.append({"pid": int(pid), "cpu_s": (int(f[11]) + int(f[12])) / TCK, "cid": m.group(1) if m else None})
        except (OSError, ValueError, IndexError):
            continue
    return out


def report(path):
    names = {}
    for line in subprocess.run(["docker", "ps", "--format", "{{.ID}} {{.Names}}"], capture_output=True, text=True).stdout.split("\n"):
        if line.strip():
            i, n = line.split()
            names[i[:12]] = n
    by = collections.defaultdict(list)
    for l in open(path):
        r = json.loads(l)
        for p in r["procs"]:
            by[(p["pid"], p["cid"])].append((r["t"], p["cpu_s"]))
    for (pid, cid), s in sorted(by.items(), key=lambda kv: kv[1][0][0]):
        t0 = s[0][0]
        w = [x for x in s if x[0] >= t0 + 60]
        rate = (w[-1][1] - w[0][1]) / (w[-1][0] - w[0][0]) if len(w) > 1 and w[-1][0] > w[0][0] else None
        print(names.get(cid, cid), "pid", pid, "start", time.strftime("%H:%M:%S", time.localtime(t0)), "life_s", round(s[-1][0] - t0),
              "cores_after_60s", None if rate is None else round(rate, 3))


if __name__ == "__main__":
    if sys.argv[1] == "--report":
        report(sys.argv[2])
    else:
        with open(sys.argv[1], "a") as f:
            while True:
                f.write(json.dumps({"t": time.time(), "procs": sample()}) + "\n"); f.flush()
                time.sleep(2)
