# M10 working notes

Part 1: oomwoo-ros2-tools branch `m10-tick-param` (from 8f7bef7), commit 9bf4471: `tick_hz` parameter (default 5.0); colcon test oomwoo_coverage 18 passed. Not pushed.
Kit branch `m10`: tasks `coverage_reactive_inode_tick20` (B: tick_hz 20, window 0.30) and `coverage_reactive_inode_win` (C: 5 Hz, `config/nav_watch_amcl_reactive_win60.yaml`,
cmd_max_age_s 0.60 = 1.48 x the M7 max gap 0.405 s, chosen before the data), `bench/fullstack/m10_trace.py` / `m10_stats.py` (cmd gaps, coverage ratio, t90).
A = existing `coverage_reactive_inode` (window 0.30, 5 Hz). Overlay built from 9bf4471 in volume ohk-overlay.

## Running (started 2026-11-24 ~13:27)
- inst 1: A (1 session x 700 sim s, `results/fullstack/m10/_chains/A_inst1.txt`), then B (`B.txt`: 10 soak x 600 sim s, SIGKILL x10, SIGSTOP x5 of the reactive planner).
- inst 2: C (`C.txt`, same shape), started 60 s after B. Driver: `tools/m10_campaign.sh` (nohup, log `results/fullstack/m10/campaign.log`). Tracers m10_trace_{A,B,C}.jsonl.
- Env: OHK_RES_SUB=m10 OHK_OVERLAY=1 OHK_RUN_STAGGER_S=60, CPU rendering, sim-time health, containers ohk-sim-1/2.
- Expected duration: roughly 3.5-4 h wall (soak ~10 x 13 min, faults ~15 x 2 min each condition, two instances in parallel). Active hours may fall short of 1.0 per
  condition (sweep ends ~450 s of 600): check `summarize.py --by-task` and add sessions if so.

## Progress
    tail -3 results/fullstack/m10/campaign.log results/fullstack/m10/{1,2}/chain.log; tools/sim.sh status

## Collect (writes results/fullstack/m10/summary.txt)
    tools/m10_collect.sh

## Stop
    pkill -f m10_campaign.sh; pkill -f m9_chain.sh; OHK_RES_SUB=m10 tools/sim.sh stop all; OHK_RES_SUB=m10 tools/sim.sh down   # also stop tracers: docker exec ohk-sim-N pkill -f m10_trace.py

Still to do after the runs: docs/M10_RECON.md (tables from raw files, conclusion), host tests + `tools/dev.sh build && tools/dev.sh test` (not while a soak runs).
