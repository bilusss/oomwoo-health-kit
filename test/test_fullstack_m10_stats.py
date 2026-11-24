import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "bench" / "fullstack"))
import m10_stats as ms  # noqa: E402


def _write(tmp_path, rows):
    p = tmp_path / "t.jsonl"
    p.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    return str(p)


def test_gaps_break_at_zero_command_and_long_gaps(tmp_path):
    rows = [["cmd", 1.0, 1.0, 0.3, 0.0], ["cmd", 1.2, 1.2, 0.3, 0.0], ["cmd", 1.3, 1.3, 0.0, 0.0], ["cmd", 1.5, 1.5, 0.3, 0.0],
            ["cmd", 1.9, 1.9, 0.3, 0.0], ["cmd", 6.0, 6.0, 0.3, 0.0]]
    g = ms.gaps(rows, 2, True)
    assert [round(x, 3) for x in g] == [0.2, 0.4]          # the zero command breaks the chain, 4.1 s is a stop
    assert len(ms.gaps(rows, 2, False)) == 4               # all messages: 0.2 0.1 0.2 0.4 (4.1 s dropped)


def test_sessions_cut_at_backward_clock_and_coverage(tmp_path):
    rows = [["ratio", 1, 0.0, 0.0], ["cmd", 1, 5.0, 0.3, 0.0], ["ratio", 2, 10.0, 0.5], ["ratio", 3, 20.0, 0.91], ["ratio", 4, 30.0, 0.95],
            ["cmd", 5, 2.0, 0.3, 0.0], ["ratio", 6, 3.0, 0.1]]
    ss = ms.sessions(_write(tmp_path, rows))
    assert len(ss) == 2
    a = ms.analyse_session(ss[0])
    assert a["t90_sim"] == 20.0 and a["t90_after_t0_s"] == 15.0 and a["ratio_end"] == 0.95
    b = ms.analyse_session(ss[1])
    assert b["t90_sim"] is None and b["t90_after_t0_s"] is None


def test_summary_percentiles():
    s = ms.summary([0.2] * 99 + [0.4])
    assert s["n"] == 100 and s["p50"] == 0.2 and s["max"] == 0.4
