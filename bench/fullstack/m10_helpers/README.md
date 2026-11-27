# M10 helper scripts

Small one-off analysis scripts behind the numbers in `docs/M10_NOTES.md` (sections M10f, M10h, M10j) and the
oomwoo-ros2-tools PR for the reactive executor's `/cmd_vel` freshness. They read `results/fullstack/m10/` and most import
`bench/fullstack/m10d_stats.py`, so run them from the kit root, e.g. `python3 bench/fullstack/m10_helpers/covt.py 100 200 300`.
Not maintained; they were written against this data set only.

| script | prints |
|---|---|
| `verify_m10d.py RES` | independent re-check of the M10d numbers from the raw data: validity, `/cmd_vel` silences >= 0.5 s and odometry after them, the zero after motion, soft-stop context around Nav2 hand-offs |
| `cov.py` | end coverage, t90 and meter end per condition |
| `covt.py T...` | coverage (median/mean) at t0+T s per condition, and pairwise P(a<b) |
| `casc.py` | sessions with the post-peel-off Nav2 cascade (coverage < 0.24 at t0+100 s); reactive conditions only, the nav2 executor (J, K) is always below that mark |
| `nav.py [T]`, `nav2.py` | coverage at T and Nav2 command bursts per session |
| `act.py` | share of forward/rotate/reverse/zero commands per condition |
| `g_classify.py COND...` | what follows each 5 Hz drive_supervision stop (zero, rotate, reverse) and the silent-tick count before it |
| `g_timeline.py` | planner/Nav2 lines around each stop of one condition |
| `rev.py`, `ilv.py` | wedge-escape reverse episodes, and reverse/zero interleaving |
| `win.py COND IDX A B` | `/cmd_vel` and odometry of one session between sim A and B s |
| `jk.py`, `jk_perm.py` | M10j: nav2 executor at 5 Hz (J) vs 20 Hz (K), summary and exact permutation test |
| `cancel_lat.py` | goal-watchdog cancel latency from the copied planner logs |
