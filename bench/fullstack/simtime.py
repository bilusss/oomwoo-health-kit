"""The time of the simulation (/clock, as in trace.jsonl) for a line of cov.log.

The sim_t of a COVERAGE_REPORT counts from the start of the meter, 1 to 10 s after that of /clock. AMCL names the time of
/clock when it takes an /initialpose ("Setting pose (77.475000)"), and every run has at least one of these.
"""
import re

import numpy as np

UNIX = re.compile(r'\[(\d{10}\.\d+)\]')


def clock(path):
    """Return a function: unix time of a log line -> time of the simulation."""
    unix, sim, seen = [], [], []
    for ln in open(path, errors='replace'):
        m = re.search(r'COVERAGE_REPORT.*sim_t=([\d.]+)', ln)
        if m:
            unix.append(float(UNIX.search(ln)[1]))
            sim.append(float(m[1]))
            continue
        m = re.search(r'Setting pose \((\d+\.\d+)\)', ln)
        if m:
            seen.append((float(UNIX.search(ln)[1]), float(m[1])))
    unix, sim = np.array(unix), np.array(sim)
    late = [s - np.interp(u, unix, sim) for u, s in seen if unix[0] <= u <= unix[-1]]
    if not late:                                    # only before the first report: the rate is 1 or a little less
        late = [s + (unix[0] - u) - sim[0] for u, s in seen]
    return lambda u: np.interp(u, unix, sim) + np.median(late)


def when(ln):
    """Return the unix time of a log line, or None."""
    m = UNIX.search(ln)
    return float(m[1]) if m else None
