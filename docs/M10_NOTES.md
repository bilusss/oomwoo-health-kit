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

## Results (2026-11-24, first read, not yet reviewed)

Campaign: M10 13:27-15:41 (A 1x700 s, B, C), then M10b 15:42-16:45 (A2 = same settings as A, same harness and load, as the baseline).
`summary_m10_only.txt` = M10 alone; `summary.txt` = M10 + A2. Host load (1-min avg) median ~28-29 of 12 logical cores in every condition
except m10_A (the single 700 s session, load ~6: inst 2 was still idle). Its rate (12 stops, 84.6 per active h) matches the loaded A2 sessions
(107 stops, 80.3 per active h), so the rates do not look load-driven (n = 1); the comparison between conditions holds.

Soak, reactive executor, false MCU soft stops while active:

| condition | sessions | active h | soft stops | per active h | by aggregator state at the stop |
|---|---|---|---|---|---|
| A+A2: 5 Hz tick, window 0.30 s (baseline) | 11 | 1.47 | 119 | 80.7 | drive_supervision 76, arming 38, healthy 5 |
| B: 20 Hz tick, window 0.30 s | 10 | 1.24 | 14 | 11.3 | drive_supervision 10, healthy 4 |
| C: 5 Hz tick, window 0.60 s | 10 | 1.28 | 29 | 22.7 | drive_supervision 22, arming 1, healthy 6 |

- Command age at the stop (trace, host monotonic): drive_supervision stops sit at window + ~0.25 s (median 0.56 s, range 0.55-0.64 s for 0.30 s; median 0.86 s, range 0.85-0.91 s for 0.60 s),
  i.e. a real /cmd_vel silence longer than the window. Non-zero command gap p99: baseline 0.2-0.4 s (one skipped 5 Hz tick = 0.4 s), B 0.07 s.
- `arming` stops (38 in the baseline, 0 in B, 1 in C) have command age <= 0.06 s because Nav2's first command has just arrived: they are transit
  hand-offs where Nav2 does start driving, but 0.45-0.49 s after the executor's last command (the executor publishes nothing on the tick that
  reaches the last pass waypoint nor on the tick that sends the Nav2 goal: 0.4 s at 5 Hz, 0.1 s at 20 Hz; "Begin navigating" 0.15-0.16 s
  before the stop in all 33 A2 cases). Not "cascades after a recovery". Gone at 20 Hz or with 0.60 s.
- `healthy` (no aggregator episode, 4-6 per condition): heartbeat delivery / sim stall, not the planner; no sim-rate dip found in the last 1 s (rate >= 0.8).
- Coverage (t90 = first sim time with ratio >= 0.90 in the 600 s window): reached in B 10/10 (median ~474 s after first motion), baseline 8/11, C 5/10.
  The planner reported its route complete in 10/11 baseline, 10/10 B, 10/10 C; end-ratio medians 0.915 / 0.920 / 0.906, so the t90 counts are
  a threshold effect around 0.90, not unfinished routes. The baseline includes one stuck session (A2 inst 1 #3: ratio 0.29, 20.8 m, 4 stops).
- `uncommanded` (odom moving with no /cmd_vel newer than 0.15 s): baseline 8095, C 7769, B 73. Artefact of the 0.2 s period > 0.15 s threshold;
  it matters only if a real MCU uses a /cmd_vel timeout <= 0.2 s.
- Planner CPU: not in the soak records (run.py's end sample comes after the planner is stopped); measured separately, see Open item 2. Container total ~5.1 cores in all conditions,
  no visible difference for 20 Hz.

Faults, reactive planner (all detected within hold, 100 %), gated zero s min/med/max and distance m:

| condition | SIGKILL x10 | SIGSTOP x5 |
|---|---|---|
| baseline | 0.38/0.52/0.55 s, 0.16-0.22 m | 0.39/0.41/0.54 s, 0.16-0.21 m |
| B 20 Hz | 0.51/0.54/0.60 s, 0.18-0.24 m | 0.51/0.53/0.55 s, 0.20-0.22 m |
| C 0.60 s | 0.68/0.75/0.86 s, 0.26-0.33 m | 0.66/0.77/0.90 s, 0.26-0.34 m |

First reading: `tick_hz` 20 removes ~86 % of the false stops and keeps detection close to the baseline (median SIGKILL +0.02 s, SIGSTOP
+0.12 s; both still <= 0.60 s); a 0.60 s window removes ~72 % but adds ~0.23 s (SIGKILL) / ~0.36 s (SIGSTOP) and ~8 cm (SIGKILL) / ~13 cm (SIGSTOP) before the robot stops.
State counts in the soak table = `soft_stops[].aggregator_stack_at_event` (state, or the stale component) at the stop instant; summary.txt's blame counts are a different classification of the same stops
(baseline: drive_supervision 115 + no episode 4). `healthy` 5 here vs 4 there: summarize.py matches episodes over a time window, the table reads
the state at the stop instant; one stop differs. Not checked further. Open:
1. ~~cause of the 10 remaining B stops~~ found (2026-11-24 evening, `bench/fullstack/m10_stop_ctx.py` over the stack logs): every one of them comes
   0.45-0.50 s after bt_navigator "Begin navigating", i.e. a reactive-executor transit hand-off to Nav2 (`_tick_reactive` sends the goal and
   returns without publishing, then returns early while `awaiting`, by design: Nav2 owns /cmd_vel then), where Nav2 does not drive at once:
   "RegulatedPurePursuitController detected collision ahead!" and "Controller patience exceeded" (7), or the planner "failed to plan" (3).
   All 10 at sim 292-332 s, a similar point of the route in every session.
   Review (trace m10_trace_B.jsonl): the robot is NOT standing. The last /cmd_vel before each stop is the executor's pass command (0.35 m/s),
   0.55-0.60 s old; odom stays at 0.34-0.35 m/s until the stop (9 of 10; 0.20 in the tenth) and drops to 0 within ~0.25 s of it; nothing zeroes the setpoint (silence
   0.98-2.42 s). So the soft stop is what stops a robot rolling on a stale setpoint while Nav2 reports a collision ahead (collision_monitor is
   disabled in this stack): not benign, and not false in drive_supervision's sense ("non-zero setpoint held without a command newer than 0.3s").
   C: all 22 drive_supervision stops follow a "Begin navigating" by 0.05-0.50 s (13 of them by 0.45-0.50 s), silence 1.0-2.6 s.
   Baseline: none of the 69 A2 drive_supervision stops has the B timing; 41 have a "Begin navigating" 0.15-0.16 s before (16) or 0.04-0.05 s
   after (25) the stop; the other 28 have none in -1.5..+0.2 s (silences 0.60-2.8 s, median ~0.60 s: at least two silent 5 Hz ticks, not one).
   Not something tick_hz can fix; candidate fix on the executor side: publish a zero Twist when handing a transit to Nav2 (a zero setpoint
   gets coast_max_s 0.5 s in drive_supervision). Making drive_supervision lenient during transits would remove the only stop in this case;
2. ~~planner CPU at 20 Hz~~ measured (attempt 2, item 4): coverage_planner 0.524 / 0.520 cores at 5 Hz, 0.526 / 0.526 at 20 Hz
   (`results/fullstack/m10/cpu_probe.jsonl`, `cpu2.log`): no measurable cost of the 20 Hz tick; the ~0.5 core does not scale with the tick rate (not investigated further);
3. review pass of these numbers before anything goes upstream.
4. Planner CPU, attempt 1 (`tools/m10_cpu.sh`, label `m10_cpu`, 19:00): a `cpu_cores_planner` field in run.py read 0.0 for all 4 sessions:
   run.py's end sample is taken after the job has stopped the planner, so the per-comm sampler never sees it ("live processes only").
   The field was reverted. Attempt 2 (`tools/m10_cpu2.sh`, label `m10_cpu2`): host-side probe `bench/fullstack/m10_cpu_probe.py`
   (utime+stime of every `coverage_pl*` process every 2 s, with its container), same crossed design (inst 1: 5 Hz then 20 Hz, inst 2 reverse).
   Soft stops in attempt 1 (one 600 s session each, host load ~22-23): 5 Hz 10 and 11, 20 Hz 1 and 1.

### M10d (planned/launched 2026-11-24)
Tests the transit hand-off fix found by the review (open item 1): the reactive executor publishes one zero Twist when it hands a transit
to Nav2 (also at pose loss and end of coverage; not at waypoint-reached). Build: oomwoo-ros2-tools `m10-handoff-test` = 9bf4471 (tick_hz)
+ rename + fix, overlay commit 94dfe44 (`/overlay/.overlay_built`). Upstream candidate branches: `coverage-tick-hz`, `reactive-handoff-zero`.
- D (inst 1): 20 Hz + fix, task `coverage_reactive_inode_tick20`; E (inst 2): 5 Hz (default) + fix, task `coverage_reactive_inode`.
  Each: 10 soak sessions x 600 sim s (labels `m10_D_soak` / `m10_E_soak`), then 10 x `sigkill_coverage_fast` (`m10_D_faults` / `m10_E_faults`); no SIGSTOP series.
- Driver `tools/m10d_campaign.sh` (chains `_chains/D.txt`, `E.txt`; traces `m10_trace_D`/`m10_trace_E`), log `campaign_d.log`; ETA ~2.5 h.
- Collect: the driver ends with `tools/m10_collect.sh` (now lists D/E fault labels and prints the soak table per file, because A2 and E share a task name); rerun it by hand any time.
- Compare to A2 (5 Hz, no fix) and B (20 Hz, no fix): drive_supervision soft stops, silence after "Begin navigating", detection latency.

### M10d results (2026-11-24 evening; computed with `bench/fullstack/m10d_stats.py`, output in the tables below)

Campaign 19:43-21:42. D = `tick_hz` 20 + hand-off fix (inst 1), E = 5 Hz default + fix (inst 2); test build 94dfe44. Host load (1-min median of session medians) 28.2 (D), 28.5 (E), like the others.
Validity: D 9 valid of 10 (inst 1 `sessions.jsonl` line 24, session 4: checks armed / clock_advanced / robot_moved / gating_in_path / rtf_as_requested failed, a startup failure, no data; its trace part is 241 s and is excluded),
E 10 of 10 soak. Faults: D 10/10 valid, E 9 valid of 10 (first trial: armed / steady_driving / target_found failed, startup).

**Active-time artefact.** `summarize.active_seconds()` ends the active period at the LAST motion event (soft stop, health event, uncommanded-motion event). With few events it
ends early: D has 0 soft stops and 13 uncommanded events, so it gets 263-326 s per session although the robot drives 499-544 s (first to last non-zero /cmd_vel in the trace).
So "per active hour" from summarize.py is not comparable across conditions: a condition with fewer events gets less active time and the rate per hour is pushed up (D 0.74 h by events vs 1.31 h by the trace, E 1.01 h vs 1.47 h). The columns below add two measures that do not depend on events: stops per session (all sessions 600-700 sim s) and per km (odometry path
`distance_m`), plus per hour from the trace (first to last non-zero `/cmd_vel` of each valid session, sim s).

| condition | valid | stops | per session | km | per km | active h (summarize) | per h (summarize) | active h (trace) | per h (trace) |
|---|---|---|---|---|---|---|---|---|---|
| baseline (A + A2, 5 Hz) | 11 | 119 | 10.8 | 0.693 | 171.7 | 1.47 | 80.7 | 1.61 | 73.7 |
| B (20 Hz) | 10 | 14 | 1.4 | 0.725 | 19.3 | 1.24 | 11.3 | 1.45 | 9.7 |
| C (5 Hz, window 0.60 s) | 10 | 29 | 2.9 | 0.693 | 41.8 | 1.28 | 22.7 | 1.51 | 19.2 |
| D (20 Hz + fix) | 9 | 0 | 0.0 | 0.653 | 0.0 | 0.74 | 0.0 | 1.31 | 0.0 |
| E (5 Hz + fix) | 10 | 61 | 6.1 | 0.686 | 88.9 | 1.01 | 60.6 | 1.47 | 41.5 |

The summarize.py columns reproduce summary.txt (80.7, 11.3, 22.7, 60.6). E against the baseline: 6.1 vs 10.8 per session (-44 %), 88.9 vs 171.7 per km (-48 %), 41.5 vs 73.7 per trace hour (-44 %),
but only -25 % per summarize hour (60.6 vs 80.7), because E's active time by events (1.01 h) is also shortened. The per-session, per-km and trace-hour numbers agree with each other; use those.

Coverage and time (valid sessions): ratio at the end, median 0.915 / 0.920 / 0.906 / 0.925 / 0.919 (baseline, B, C, D, E); t90 reached 8/11, 10/10, 5/10, 9/9, 8/10, median time from first motion
474.7 / 473.7 / 501.7 / 464.0 / 471.1 s; planner reported route complete 10/11, 10/10, 10/10, 9/9, 10/10; last non-zero /cmd_vel at median sim 542.5 / 535.1 / 558.4 / 542.9 / 550.1 s;
path per session 63 m (baseline, includes the stuck session) vs 72.5 (B) vs 72.6 (D). The fix has no measurable time cost: D is not slower than B (t90 464 vs 474 s, same ratio, same path length).

**Hand-off behaviour in the trace** (every `/cmd_vel` silence of 0.5-10 s sim, by its last command; odometry |v| 0.5 s after that command):

| condition | silences after a non-zero command (base rolls on it) | silence length | odom 0.5 s later, median / max | silences after a zero command | odom 0.5 s later |
|---|---|---|---|---|---|
| baseline | 76 | median 0.66, max 2.98 s | 0.222 / 0.35 | 118 | 0 |
| B | 10 | 0.97-2.41 s (median 1.83) | 0.33 / 0.35 | 19 | 0 (max 0.024) |
| C | 73 | median 0.67, max 2.6 s | 0.132 / 0.35 | 79 | 0 |
| D | 0 | | | 23 | 0 |
| E | 56 | median 0.60, max 0.8 s | 0.127 / 0.35 | 76 | 0 |

B's 10 silences with a live command are the hand-offs found in the review. With the fix D has none. Zero commands that follow motion and start a silence (a stop or hand-off): D 9, last
non-zero command 0.1 s earlier (two 20 Hz ticks: the waypoint-reached tick publishes nothing, the next sends the zero and the goal), odometry 0.245 m/s median at the zero (the base was still moving), 0.0 at +0.25 s and +0.5 s (max over all 9). E has 24 of them, last non-zero 0.4 s median (0.8 max) earlier.
E's remaining stale silences (56, 0.6-0.8 s; review 2026-11-27): 37 end with the fix's zero (the waypoint-reached tick publishes nothing and the dispatch tick came late), 19 end with the next pass command (mid-pass). Each matches one of E's 56 drive_supervision stops (below).

**E's 61 stops** (`m10d_stats.py`, Nav2 events from the stack log, command age from the trace on the host monotonic clock): 56 drive_supervision, 5 `healthy`.
- 29 have a "Begin navigating" 0.04-0.06 s AFTER the stop (inside -1.5..+0.2 s): all 29 have the last command 0.55-0.57 s old, non-zero but slow (0.105-0.128 m/s, the pass approach to the last waypoint),
  and the next `/cmd_vel` after the stop is the fix's zero Twist (0.04-0.05 s after the stop, 29 of 29). I.e. at 5 Hz the tick that reaches the waypoint publishes nothing and the zero only comes with the goal
  on the next tick, which here was late (0.6 s since the last pass command): the stop fires first, then the zero arrives. Not the old failure (robot rolling at 0.35 m/s for 1-2.4 s). In B (20 Hz) this window is 0.15 s and none of its stops has this shape.
  3 of the 29 also have "detected collision ahead" from Nav2 at +0.05 s.
- 32 have no Nav2 event in the window: command age median 0.559 s (range 0.01-13.84 s), last command non-zero in 31 of them (the 5 Hz skipped ticks that tick_hz removes in B).
  Review 2026-11-27: 8 of these 32 are hand-offs too, just outside the +0.2 s window: "Begin navigating" and the fix's zero both 0.24-0.25 s after the stop, last command 0.35 m/s and 0.55-0.56 s old.
  So E = 37 hand-off stops with a late zero + 19 mid-pass silences (age 0.55-0.58 s, the next pass command 0.04-0.05 s after the stop) + 5 `healthy` (age 0.01-0.4 s, or a 13.8 s old zero setpoint).
  Baseline for comparison: 29 of its 119 stops have the 29-shape above ("Begin navigating" 0.04-0.05 s after the stop), 9 more have it 0.2-1.0 s after; E has none of the 55 baseline stops that come after "Begin navigating".
  Straight-cruise gaps of two tick periods (0.4 s at 5 Hz, 0.1 s at 20 Hz, both commands 0.35 m/s) number about 270 in each of baseline, B and E (not 4x fewer at 20 Hz), and 78-89 % recur 1.0-1.3 s (or twice that)
  after another one: the waypoint spacing (0.4 m at 0.35 m/s = 1.14 s). So most of them are the waypoint-reached tick, which publishes nothing by design, not late timer ticks; a 5 Hz stop needs one late tick on top (0.6 s).
- Age over all 61: median 0.559 s, as in the baseline (0.558) and B (0.554).
The 20 Hz remedy (D) removes both kinds: 0 stops in 9 valid sessions.

Faults, reactive planner SIGKILL (all detected within hold), gated zero min/median/max and distance, per label (summarize_faults.py `--label`; summary.txt merges D with B and E with A2 because the task names match):

| condition | valid | gated zero s | distance m | host load median / max |
|---|---|---|---|---|
| baseline (A2) | 10 | 0.38 / 0.52 / 0.55 | 0.16-0.22 | 21.8 / 27.1 |
| B (20 Hz) | 10 | 0.51 / 0.54 / 0.60 | 0.18-0.24 | 20.9 / 26.8 |
| D (20 Hz + fix) | 10 | 0.51 / 0.52 / 0.59 | 0.20-0.23 | 24.1 / 28.8 |
| E (5 Hz + fix) | 9 | 0.39 / 0.44 / 0.55 | 0.16-0.22 | 4.1 / 15.6 |

Detection is unchanged by the fix at 20 Hz (D 0.52 vs B 0.54 median). E's SIGKILL trials ran on a much quieter host (load 4.1 vs 21-24 for the others: inst 1 had finished), so its 0.44 s median is not a clean
comparison with the baseline's 0.52 s; the min/max are inside the baseline range. No SIGSTOP series for D/E. The fix touches only ticks that publish a zero; a SIGKILL of the planner is independent of it.

Not inconsistent but worth knowing: Nav2 logs "detected collision ahead" 405 times in D's 9 valid soak sessions, 958 in E's 10 and 434 in B's 10 (the log lines remain; the fix removes the base rolling on a stale command meanwhile, not the lines).
Per-condition counts come from the same script run; `results/fullstack/m10/summary.txt` was not changed. Reproduce: `python3 bench/fullstack/m10d_stats.py` (from the repo root).

### M10f (option A re-run)
Review found that at 5 Hz the tick that reaches a waypoint returns without publishing, so a zero for a following Nav2 transit went out one tick later (about 0.6 s of a stale command; 37 of 61 stops in E). Fix v2 zeroes the pass command on the waypoint-reached tick when the next waypoint is a transit. Conditions: F = 20 Hz + fix v2 (inst 1, task `coverage_reactive_inode_tick20`), G = 5 Hz + fix v2 (inst 2, task `coverage_reactive_inode`); each 10 soak x 600 sim s (labels `m10_F_soak` / `m10_G_soak`), then sigkill_coverage_fast x10 (`m10_F_faults` / `m10_G_faults`). Overlay built from oomwoo-ros2-tools `m10-handoff-test` at 7e1d1e3 (tick_hz + in-node health beat + fix + option A). Started 2026-11-27 18:09 (+01:00) with `tools/m10f_campaign.sh` (log `results/fullstack/m10/campaign_f.log`, chains `_chains/F.txt`, `G.txt`, traces `m10_trace_F/G`), ETA about 2.5 h (about 20:40). The script ends with `tools/m10_collect.sh`; then `python3 bench/fullstack/m10d_stats.py` (now includes F and G; fixed `odom_at` to return |v| and widened the hand-off window to +1.0 s, plus "next /cmd_vel after the stop is zero"). Note the D/E hand-off counts above used the old +0.2 s window, so rerun the script for comparable D/E numbers.

### M10f results (2026-11-27 20:23; `m10d_stats.py`, hand-off window -1.5..+1.0 s)
The chains ran, but the records, traces and stack logs landed in `results/fullstack/{1,2}/` (the containers had been started without `OHK_RES_SUB=m10`, and `tools/sim.sh up` keeps a running container even when its `/results` mount differs). Moved into `m10/{1,2}/` (sessions/faults/run.log lines appended, traces and stack logs moved); the tracked M8 files in `results/fullstack/{1,2}/` restored with `git checkout`. The tracer also outlived the campaign: it ignores SIGTERM, so the final `pkill` did nothing; stopped with SIGINT (the trace files are valid JSONL; the idle tail after the campaign is not a session and does not change the numbers).

| cond | valid | stops | per session | per km | drive_supervision | stale non-zero silences >= 0.5 s (max) |
|---|---|---|---|---|---|---|
| D (20 Hz + fix v1) | 9/10 | 0 | 0 | 0 | 0 | 0 |
| E (5 Hz + fix v1) | 10/10 | 61 | 6.1 | 88.9 | 56 | 56 (0.8 s) |
| F (20 Hz + fix v1 + option A) | 9/10 | 4 | 0.44 | 6.1 | 0 (4 `healthy`) | 0 |
| G (5 Hz + fix v1 + option A) | 10/10 | 64 | 6.4 | 96.1 | 60 | 60 (0.8 s) |

Option A did nothing at 5 Hz. Why (from the traces, `/cmd_vel` around each drive_supervision stop):
- Every 5 Hz stop has 2 (53 of 60 in G) or 3 (7) silent ticks between the last non-zero command and the next command, on the 0.2 s grid (not late ticks). A single silent tick (0.4 s gap) never stops: the stop comes at a command age of 0.55-0.57 s (0.30 s window + watcher period + 150 ms MCU heartbeat timeout).
- What follows the silence in G: zero + Nav2 dispatch 42, rotate in place 8, reverse 10 (E: 37 / 10 / 9).
- Silent `_tick_reactive` returns while a pass command stands: waypoint reached, no-progress skip, wedge escape decided, gap-fill restart. Two in a row:
  - pass end: each pass ends with its end point appended after the 0.4 m substeps (`ks.append(b)`), so the last segment can be shorter than `reach_tol` (0.12 m); both waypoints are reached on consecutive ticks (rotate cases, and hand-off cases where the next target only turns out to be a transit after `_skip_waypoint` drops cleaned waypoints). Option A looked one waypoint ahead without `_skip_waypoint`, so it did not see the transit.
  - no-progress skip, then `_maybe_wedge_escape` on the next tick (reverse cases).
- Not verified per event (the planner log is overwritten per session); the classification is from the command after the silence, plus the code paths.

Replacement (option B, oomwoo-ros2-tools `reactive-handoff-zero` c05b06c, sim build `m10-sametick-test` 773b573): the reach check loops, so the tick that reaches a waypoint acts on the next one in the same tick (drives toward it, or zeroes and dispatches a transit); the tick that decides a wedge escape zeroes a live pass command. The no-progress skip and the gap-fill restart still return silently (one period). Option A is removed from the PR branch (first commit 17c60f2 = fix v1 only).

### M10h (option B re-run)
H = 20 Hz + option B (inst 1, task `coverage_reactive_inode_tick20`), I = 5 Hz + option B (inst 2, task `coverage_reactive_inode`); each 10 soak x 600 sim s (`m10_H_soak` / `m10_I_soak`), then sigkill_coverage_fast x10 (`m10_H_faults` / `m10_I_faults`). Overlay 773b573. Containers recreated with `OHK_RES_SUB=m10 OHK_OVERLAY=1`; `tools/m10h_campaign.sh` now aborts unless both `/results` mounts point at `results/fullstack/m10/<i>` and both overlays are at the expected commit, and stops the tracer with SIGINT. Started 2026-11-27 20:34 (+01:00), log `results/fullstack/m10/campaign_h.log`, ETA about 22:50.

### M10h results (2026-11-27 22:34; `m10d_stats.py`, `bench/fullstack/m10_helpers/` (covt.py coverage over time, casc.py cascade count, cancel_lat.py))
| cond | valid | soft stops | /session | /km | blame | coverage end median (mean) | sessions reaching 90 % |
|---|---|---|---|---|---|---|---|
| D 20 Hz + fix v1 | 9 | 0 | 0 | 0 | none | 0.925 (0.925) | 9/9 |
| E 5 Hz + fix v1 | 10 | 61 | 6.1 | 88.9 | 56 drive_supervision, 5 healthy | 0.919 (0.912) | 8/10 |
| G 5 Hz + option A | 10 | 64 | 6.4 | 96.1 | 60 drive_supervision, 4 healthy | 0.921 (0.917) | 9/10 |
| H 20 Hz + option B | 10 | 2 | 0.2 | 2.8 | 2 healthy | 0.923 (0.921) | 10/10 |
| I 5 Hz + option B | 10 | 3 | 0.3 | 4.2 | 3 healthy | 0.903 (0.903) | 6/10 |

- Option B removes the silent ticks: no `/cmd_vel` silence >= 0.5 s after a non-zero command in H or I (E 56, G 60), and no drive_supervision stop in either.
- But I covers slower: mean coverage 0.228 at t0+100 s (E/G 0.294), 0.872 at t0+500 s (E 0.903, G 0.914). Up to t0+46 s I is identical to every other condition (0.140); the loss starts right after the bumper peel-off near waypoint 17 that every condition hits at ~44 s.
- Mechanism (planner logs copied from the containers to `results/fullstack/m10/<i>/planner_logs/`, Nav2 lines in the stack logs): after the peel-off the transit to waypoint 18 starts with the robot still next to the obstacle; RegulatedPurePursuit reports "collision ahead", controller patience is exceeded, the spin recovery exits with "Collision Ahead", the goal watchdog skips the waypoint after ~6 s, the next transit fails the same way, then a blind wedge-escape reverse, and so on. In the worst session at least waypoints 18-46 were skipped this way.
- This cascade is pre-existing: it also occurs in the upstream baseline (2/11 sessions with coverage < 0.24 at t0+100 s) and in C (2/10); E, G, D, F, H 0. In I 4/10. Option B only changes the 5 Hz path (no more 0.2-0.4 s of stale forward command past each reached waypoint), so the robot ends the peel-off at a different spot (e.g. (-1.27, -0.94) instead of (-1.38, -0.80)), from where Nav2 refuses to move more often.
- Planner `stuck`/`unreachable` counts: 5 Hz conditions 1-18 per session, 20 Hz 0-5. The 5 Hz reactive drive is generally rougher.
- Reverse commands interleaved with a zero 0.03 s later (escape nearly ineffective for ~0.8 s) appear during some escapes in every condition; source not identified, not specific to option B.
- `act_h(summ)` of I is ~20 s in 7 sessions: summarize.py's active time ends at the last motion event, and those sessions have none. Use the trace-based active time.
- CPU: python3 processes in the container 0.83-0.85 cores at both rates (no measurable cost of 20 Hz).

Decision: the PR proposes fix v1 + tick_hz with a 20 Hz default (= condition D: 0 stops, best coverage). Option B is left out (no benefit at 20 Hz, path sensitivity at 5 Hz); the post-peel-off Nav2 cascade is a separate issue.

### M10j (nav2 executor at the 20 Hz default)
Overlay `m10-pr-test` 1010e6f = D overlay 94dfe44 + `DEFAULT_TICK_HZ = 20.0`. K = nav2 executor at the new default (inst 1, task `coverage_inode`), J = nav2 executor at `tick_hz` 5.0 (inst 2, new task `coverage_inode_tick5`); 8 soak x 600 sim s each (`m10_K_soak` / `m10_J_soak`). `tools/m10j_campaign.sh`, started 2026-11-27 22:48, log `results/fullstack/m10/campaign_j.log`.

### M10j results (2026-11-28 00:13; `bench/fullstack/m10_helpers/` jk.py, jk_perm.py, `m10d_stats.py`)
| cond | valid | coverage end median (mean) | skipped waypoints (`unreachable`) / by the goal watchdog (`stuck`) per session | Nav2 recovery intervals per session | soft stops | blame |
|---|---|---|---|---|---|---|
| J nav2, 5 Hz | 8/8 | 0.650 (0.649) | 2.9 / 3.3 | 6.0 | 2 | 2 healthy |
| K nav2, 20 Hz default | 8/8 | 0.651 (0.654) | 3.4 / 3.5 | 6.8 | 4 | 4 healthy |

- No difference beyond the spread between sessions: exact permutation test on the 8 + 8 per-session values, p 0.17 (coverage), 0.45 (stuck), 0.82 (unreachable), 0.52 (recoveries). Coverage over time (median) at t0+100/200/300/400/500 s: J 0.137/0.276/0.415/0.519/0.574, K 0.140/0.281/0.416/0.525/0.576.
- Neither finishes the 234-waypoint plan in 600 sim s (last waypoint ~130 in every session, `complete` 0/8 both); same path length (0.35 km per condition).
- All 6 soft stops are `healthy` (monitor healthy, no stale or missing critical, "no heartbeat for 0.150-0.152 s" with the next heartbeat 0-1 ms later) and each falls 2-3 s after the OTHER instance starts a session (K stops at 22:49:26 / 22:59:54 / 23:20:50 / 23:52:13 vs J session starts 22:49:23 / 22:59:52 / 23:20:48 / 23:52:11; J stops 22:58:52 / 00:01:34 vs K starts 22:58:49 / 00:01:31). That is host load from the stack launch. Across M10 the `healthy` stops sit at sim ~55-70 s or ~525-585 s, i.e. wherever the other instance's session boundary falls, in every condition (0-6 per condition).
- hb_gaps > 200 ms: none in either condition.
- `stuck` and `unreachable` overlap: in the planner logs every "stuck (no progress); skipping" is followed 14-35 ms later by "unreachable after 2 tries; skipping" for the same waypoint (the watchdog's cancel coming back as a result), so `unreachable` is the number of skipped waypoints and `stuck` the part the goal watchdog skipped. Same for the M10h counts.
- Planner logs of J/K copied to `results/fullstack/m10/{1,2}/planner_logs/` (only the coverage_planner logs; the other python3 node logs were left out).

Result: the 20 Hz default costs nothing measurable for the nav2 executor (the Pi runtime's default). The PR goes out as fix v1 + `tick_hz` + 20 Hz default.
