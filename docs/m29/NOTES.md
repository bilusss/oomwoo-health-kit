# M29 (2026-12-27): what is ready to go upstream, and the runs behind it

Runs on GitHub Actions (fork branch `exp-ab`, workflow `sim-ab`), one headless run per runner. Reports and
`runs.txt` (one line per run, from `bench/fullstack/sd_summary.py`) are in `results/fullstack/<batch>`; the raw
traces stay local. "Apartments" = the ten flats of `worlds/sd`.

## base1: jazzy 71a81fd (run 49177162109)

| world, executor | runs | reached 90 % | coverage median (range) | contact s median | all 25 escapes used |
|---|---|---|---|---|---|
| apartments, reactive | 20 | 7 | 0.668 (0.066-0.954) | 213 | 19 |
| apartments, nav2 | 20 | 7 | 0.772 (0.134-0.959) | 157 | 20 |
| living_room, reactive | 4 | 3 | 0.914 (0.880-0.918) | 24 | 0 |
| living_room, nav2 | 4 | 1 | 0.898 (0.894-0.907) | 31 | 0 |

- 23 of the 40 apartment runs end on the plateau rule. The escape budget is overdrawn in 38, and 31 of those then
  skip 10 or more waypoints as stuck (`budget_end.py`).
- Never cleaned to 90 %: 01e6ff14, 43f2fe58, 4a785828, d41feb2e, f9cb46b7. Always: 4622525a, 9a72d277.
- Contact time by object: walls 2217 s, dining sets 1460, sofas 621, desk chairs 385, floor lamps 221, coffee tables
  221, beds 208.
- The longest run took 2485 s of sim time, so the runner's default limit of 3600 s is enough.

## Escape cap: 25 against 100 escapes per run (esc1 and esc3, already run in December)

Runs that stay wedged after the budget: 14 against 4 of 20 (esc1), 16 against 6 of 20 (esc3); together 30 against 10
of 40, Fisher p = 0.000015. Reached 90 %: 15 against 22 of 40, p = 0.18. The 26 `jazzy` runs in test_room and
living_room (base1, est1, esc3) used at most 22 escapes, so the gate worlds don't notice the cap. Branch
`escape-cap-100` (12adac6): default 100 and a launch argument.

## est1: who tells the planner what is clean (run 49177739956, estimator 897111a)

| world, executor | meter: reached 90 % | estimator | none |
|---|---|---|---|
| test_room, reactive | 3/4 | 4/4 | 4/4 |
| living_room, reactive | 4/6 | 4/6 | 6/6 |
| living_room, nav2 | 3/4 | 3/4 | 1/4 |
| 5 apartments, reactive | 3/5 | 4/5 | 3/5 |

- The estimate ends 1.1 points above the truth on average (0.2 to 3.8, n = 19), with no pose jumps.
- Runs without any feedback reach 90 % as often. Feedback saves driving: final efficiency of full sweeps, median,
  meter / estimator / none: test_room 0.713 / 0.746 / 0.678, living_room reactive 0.488 / 0.474 / 0.406, living_room
  nav2 0.481 / 0.473 / 0.435, apartments 0.515 / 0.495 / 0.481.
- The estimator was then rewritten (`belief-coverage` 9e4d1f4: one node, half the code); est2 repeats the comparison
  on that commit.

## est2: meter against the rewritten estimator (run 52143069071, build 9e4d1f4)

| world, executor | reached 90 %: meter | estimator | median efficiency at 90 %: meter | estimator |
|---|---|---|---|---|
| test_room, reactive | 3/4 | 2/4 | 0.903 | 0.907 |
| test_room, nav2 | 2/2 | 2/2 | 0.916 | 0.905 |
| living_room, reactive | 5/6 | 5/6 | 0.476 | 0.484 |
| living_room, nav2 | 3/4 | 2/4 | 0.496 | 0.475 |
| 10 apartments, reactive | 5/10 | 5/10 | 0.570 | 0.583 |

- Together 18 against 16 of 26. Mean coverage in the apartments 0.787 against 0.722, one run per flat and arm. Seven
  flats end within 0.03 of each other. The other three are 01e6ff14 (0.945 against 0.466, wedged at the dining set),
  c75a7f14 (0.880 against 0.509) and d41feb2e (0.659 against 0.921): flats where one wedge decides the run, and where
  base1 also ends anywhere between 0.07 and 0.92.
- The estimate ends 0.6 points above the truth on average (0.0 to 1.5, n = 26); the largest difference in the
  planner's log is 2.3 (`bench/fullstack/belief_error.py est2 2`).
- The three failed test_room runs (one meter, two estimator) are the known sofa failure of docs/FINDINGS.md: contact with
  the sofa at 371-374 s, the peel-off escape 1.5 s later, AMCL more than 0.3 m off another 1-2 s later and never back. In
  one of them the error grows to 4 m, and the estimate still ends within 0.1 points of the meter, because the robot
  hardly covers new floor after that. The straight escape and the reflex fix this failure (esc branch).

## Tactile layer, last confirmation (tac4 run 49177611748, tac4seq 49177659064, build f6582ee)

- test_room_low (boxes under the LiDAR): reactive 2/6 -> 6/6, contact 211 -> 23 s; nav2 2/4 -> 4/4, 156 -> 23 s.
- living_room 2/4 off against 1/4 on (one wedge at 0.557). Apartments 5/10 off (mean 0.775) against 4/10 on (0.652),
  with a third of the contact.
- Map kept over 5 cleanings: contact with the boxes 19.9 -> 0.2 s (median) by the 4th; coverage 0.92-0.95 against 0.96.
- It helps only with things the LiDAR can't see, and in a flat it costs coverage. Not a PR now. (Changed after all3,
  below.)

## The published image is stale (makerspet/oomwoo-ros2-tools#12)

`makerspet/oomwoo:jazzy-dev` is from 2026-11-19; the 8 PRs merged after that (#3-#5, #7-#11) are not in it, because
CI builds the image only on pushes to oomwoo-install. Fix on `image-follows-bundled-repos` in oomwoo-install. An image
built locally from today's repos (6 min 10 s, `results/image_2026-12-27`):

- `run_coverage_regression.sh`: 0.9728, efficiency 0.931, pass, returns by itself after 13 min.
- `RUNS=3 run_coverage_livingroom.sh executor:=reactive`: 0.9086, 0.9317, 0.9158; all three runs start and it returns.
- `smoke_test.sh`: 13 of 14. The failing check still wanted the oomwoo_gazebo map default dropped in b0c68c8
  (2026-08-18). With the fix (`smoke-test-map-default`): 14 of 14, and it still catches the old default and a launch
  file that doesn't load.
- The apartments pointer's command, run as written in a clean container (sd_c75a7f14, reactive): 0.475, plateau, in
  line with 0.457 and 0.465 on GitHub (`pointer_command.log`).

## esc4 and esc5: the straight escape, the bumper reflex and the cap, in the ten apartments

esc4 (run 52143071707): `jazzy` 71a81fd against the branch `escape-straight-back-and-reflex` d562e55. esc5 (run
52144549760): that branch with `max_escapes` 25 against 100 (6bf22ed). All 100 runs valid. Pooled with base1
(`arm_stats.py`; p against `jazzy`, permutation within a flat for the mean):

| executor, build | runs | reached 90 % | p | mean coverage | p | contact s median |
|---|---|---|---|---|---|---|
| reactive, `jazzy` | 40 | 17 | | 0.712 | | 215 |
| reactive, new escape + reflex | 40 | 26 | 0.07 | 0.833 | < 0.0001 | 185 |
| reactive, new escape + reflex + 100 escapes | 20 | 18 | 0.001 | 0.923 | < 0.0001 | 114 |
| nav2, `jazzy` | 30 | 12 | | 0.685 | | 161 |
| nav2, new escape | 10 | 4 | 1.0 | 0.773 | 0.07 | 188 |

- The changes need each other. New escape with 25 per run: 28 of 40 runs still end wedged (`budget_end.py`: budget
  spent, then 10+ waypoints given up as stuck). `jazzy` with 100: 10 of 40. Both together: 1 of 20, and only 4 of 20
  use up the 100.
- 43f2fe58, 4a785828, d41feb2e and f9cb46b7 never got to 90 % on `jazzy` as it is (0 of 36 reactive runs since
  December). With both changes: 8 of 8, 0.908 to 0.929.
- The two runs of 20 below 90 % are both in 9a72d277 (0.887 and 0.894), where `jazzy` always gets there (9 of 9). One of
  them used 24 escapes, so the cap can't be the reason there.
- Efficiency at 90 %: 0.586 -> 0.573 -> 0.544 (medians).
- esc4 alone: 10 against 13 of 20 reactive, 5 against 4 of 10 nav2.

## all1: every prepared change in one tree (run 52162883765, branch `exp-all-prepared` 0782d73)

`jazzy` + the heartbeats, smoke test, escape + reflex, 100 escapes, estimator, Fast DDS wait and pause branches, and two
test-only fixes (CI: 220 tests, 0 failures). 36 runs, all valid. Arm "all": as it is. Arm "robot": the planner fed by
`coverage_estimator` instead of the meter, and three pauses with a trip to the start pose (`tools/pause_probe.py`).

| world, executor | all: reached 90 % | robot | coverage: all | robot |
|---|---|---|---|---|
| test_room, reactive | 2/2 | 2/2 | 0.979, 0.919 | 0.982, 0.985 |
| test_room, nav2 | 1/1 | 1/1 | 0.971 | 0.980 |
| living_room, reactive | 2/3 | 2/3 | 0.914, 0.910, 0.886 | 0.909, 0.890, 0.903 |
| living_room, nav2 | 1/2 | 2/2 | 0.909, 0.891 | 0.903, 0.910 |
| ten flats, reactive | 9/10 | 8/10 | mean 0.881 | mean 0.850 |

- The changes work together. All trips to the start pose succeed (1.6 to 9.1 m), every stop takes at most 0.4 s and 4 cm,
  and the estimate ends 0.3 points above the meter on average (-0.3 to 1.3, n = 18).
- New escape + reflex + 100 escapes, all batches (esc5, all1 "all", all2 "off"): 44 of 50 flat runs at 90 %, mean 0.902,
  median 0.924. The four flats that `jazzy` never finished: 18 of 20.
- The three failures (both arms of 01e6ff14 at 0.47, "robot" in 4a785828 at 0.65) end **trapped** with escapes left: the
  robot stands between two legs of a dining chair, against the 3 cm high foot of the table, and goes back and forth
  within 0.15 m. Backing out 0.15 m and turning 43 degrees leads it straight back in. `budget_end.py` does not see this;
  `bench/fullstack/trapped.py` does (last 120 s within 0.3 m of one spot):

| flats, reactive | runs | end trapped |
|---|---|---|
| `jazzy` 71a81fd (base1, esc4) | 40 | 16 |
| `jazzy` 7ca8ef5, 25 / 100 escapes (esc1, esc3) | 40 / 40 | 16 / 5 |
| new escape + reflex, 25 (esc4, esc5) | 40 | 11 |
| new escape + reflex, 100 (esc5, all1, all2) | 50 | 3 |
| the same, "robot" arm (all1) | 10 | 2 |

## all2: the tactile layer on top of all that (run 52172086028, branch `exp-all-tactile` 229d83f)

`exp-all-prepared` + `tactile-layer`, `tactile:=false` against `tactile:=true`, 50 runs, all valid.

| world | runs | reached 90 %: off | tactile | mean coverage: off | tactile | contact s: off | tactile | escapes: off | tactile |
|---|---|---|---|---|---|---|---|---|---|
| ten flats | 20 + 20 | 17 | 14 | 0.890 | 0.725 | 126 | 62 | 74 | 41 |
| living_room | 3 + 3 | 3 | 0 | 0.907 | 0.884 | 20 | 18 | 11 | 8 |
| test_room_low | 2 + 2 | 2 | 2 | 0.945 | 0.956 | 126 | 26 | 76 | 15 |

(Contact and escapes are medians per run.)

- Half the contact, half the escapes, and 01e6ff14 is no longer a trap (0.946 and 0.940).
- But five flat runs collapse at 0.00 to 0.42. The robot **walls itself in**: Nav2 can't plan from or through the
  keep-out around a contact (0.10 m disc + the 0.1745 m robot radius), so a few contacts in a doorway, or beside the
  robot, end the run.
  "Failed to create plan" 92 to 245 times per run (8 to 18 in good runs). Nav2 clears its costmap after each failed plan, and
  bump_map marks the same cells again half a second later.
- Fix (89ac017): after three wedge escapes in a row without reaching a waypoint the planner calls a new
  `bump_map/forget` service. Tested in all3.

## all3: the tactile layer that can forget (run 52182413972, branch `exp-tactile-forget` df5b82e)

`exp-all-tactile` + 89ac017, with 0.10 m marks and with single cells (`tactile_disc:=0.0`). 56 runs, all valid. "None" is
the same driving code without the layer: esc5, all1 "all" and all2 "off".

| ten flats, reactive | runs | reached 90 % | mean coverage | lowest | trapped | contact s | escapes |
|---|---|---|---|---|---|---|---|
| none | 50 | 44 | 0.902 | 0.469 | 3 | 114 | 67 |
| layer, never forgets (all2) | 20 | 14 | 0.725 | 0.004 | 2 | 62 | 41 |
| layer, forgets, 0.10 m marks | 20 | 16 | 0.912 | 0.853 | 0 | 70 | 48 |
| layer, forgets, single cells | 20 | 19 | 0.916 | 0.646 | 1 | 79 | 50 |

- No more collapses. Against "none" the single-cell version has 34 s less contact and 14 fewer escapes per run (mean
  difference, permutation within a flat, both p < 0.0001). Coverage is the same (+0.014, p = 0.55).
- living_room: 4/4 with single cells (mean 0.917), 2/4 with 0.10 m marks (0.894), 5/6 without the layer (0.905).
  test_room_low: 0.963 and 0.964 with 32 s of contact against 0.945 with 126 s. test_room: 0.977 and 0.978.
- 9 of 20 (single cells) and 11 of 20 flat runs forget at least once, up to 6 times; no run in the other worlds does.
- The single-cell version was picked after seeing both, so its 19/20 is a bit flattering. It is also the simpler one.
- Clean branch: `bump-map-layer` bbeab4d = `tactile-layer` + the forget commit + single-cell marks as the default (174
  tests). Before it is opened: merge with the `jazzy` of that day (small conflicts with the escape and estimator branches: an
  import list in a test and the arguments in coverage_regression.launch.py; resolved once in `exp-all-tactile`), and one more
  batch with the nav2 executor and more runs in test_room_low.

## all4: the missing runs for the tactile layer (run 52352833195, df5b82e, off against single cells)

48 runs, all valid: nav2 in six flats, living_room, test_room and test_room_low, and more reactive runs in test_room_low.

| world, executor | runs | reached 90 %: off | on | mean coverage: off | on | contact s: off | on |
|---|---|---|---|---|---|---|---|
| test_room_low, reactive | 6 + 6 | 6 | 6 | 0.941 | 0.959 | 109 | 39 |
| test_room_low, nav2 | 6 + 6 | 6 | 6 | 0.942 | 0.948 | 92 | 32 |
| six flats, nav2 | 6 + 6 | 5 | 6 | 0.921 | 0.926 | 86 | 70 |
| living_room, nav2 | 4 + 4 | 3 | 2 | 0.902 | 0.897 | 21 | 17 |
| test_room, nav2 | 2 + 2 | 2 | 2 | 0.968 | 0.973 | 1 | 0 |

- test_room_low: contact, escapes and the time to 90 % (reactive 812 -> 604 s, nav2 1051 -> 801 s) all fall with p < 0.01.
- Flats with nav2: 16 s less contact per run (p = 0.03), coverage the same.
- With this the text of the PR is complete (`drafts/pr-bump-map-layer-body.md`); before opening it only the merge with that
  day's `jazzy` is left.

## job1: the same job with and without pauses (run 52151703050, branch `planner-pause-resume` f290626)

`tools/pause_probe.py` pauses the job at 25, 50 and 75 % coverage for 15 s; at 50 % it also drives back to the start pose
through Nav2. 21 runs against 21 without, all valid. Coverage without the paused stretches
(`bench/fullstack/pause_ab.py`, per run in `results/fullstack/job1/pauses.txt`):

| world, executor | runs | reached 90 %: plain | pauses | median coverage: plain | pauses |
|---|---|---|---|---|---|
| test_room, reactive | 3 + 3 | 2 | 2 | 0.974 | 0.965 |
| test_room, nav2 | 3 + 3 | 3 | 3 | 0.971 | 0.964 |
| living_room, reactive | 5 + 5 | 4 | 4 | 0.910 | 0.907 |
| living_room, nav2 | 4 + 4 | 3 | 3 | 0.903 | 0.905 |
| 4622525a, 9a72d277, ac7ce973, reactive | 6 + 6 | 5 | 5 | 0.927 | 0.929 |

- 62 pauses (one run hit the plateau before 75 %). Standstill within 0.42 s and 4.1 cm, at most 2 mm of drift while
  paused. All 21 trips reached the start pose (1.6 to 6.9 m). Moving again after 0.5 s (median), 9.6 s at most.
- The coverage_meter keeps counting while the job is paused, up to 0.03 per run.
- Later commits on the branch: a job that waits for `~/start` can't be paused; std_srvs moved in package.xml so that
  it merges with the heartbeat PR; docs.

## job2 + job4: before and after the pause PR, without pauses (runs 52341356187 and 52352566578)

The maintainer asked for this comparison (discussion #93, 2026-12-28). `jazzy` 71a81fd against `planner-pause-resume`
bc5d0c3, both built on the `jazzy-dev` image of 2026-12-27. job2 had one low run "after" (test_room 0.872), so the whole
batch was repeated; that both would be pooled was decided before job4 was started. 136 runs, all valid
(`bench/fullstack/before_after.py`):

| world, executor | runs | reached 90 %: before | after | mean coverage: before | after |
|---|---|---|---|---|---|
| living_room, reactive | 24 + 24 | 19 | 21 | 0.905 | 0.908 |
| living_room, nav2 | 16 + 16 | 13 | 12 | 0.905 | 0.906 |
| test_room, reactive | 16 + 16 | 13 | 14 | 0.963 | 0.967 |
| test_room, nav2 | 12 + 12 | 12 | 12 | 0.973 | 0.974 |
| all | 68 + 68 | 57 | 59 | 0.930 | 0.933 |

- Difference of the means +0.002 (bootstrap within a world, 95 %: -0.004 to +0.009; permutation p = 0.51). Time to 90 %,
  efficiency, contact and escapes: no difference with p < 0.05 either.
- The five low test_room runs (3 before, 2 after) are the known wedge: a bumper escape that turns, beside the sofa at
  waypoint 239 or 240, then 15 to 23 escapes without getting away. The escape PR fixes it (19 of 19).

## job3: the same commit with pauses (run 52341381269)

As job1, 21 runs, all valid. 63 of 63 pauses worked: standstill after 0.35 s (median, 0.48 at most) and 4.2 cm at most, no
drift, status `paused` within 0.2 s, all 21 trips reached the start pose (1.6 to 6.8 m). 19 of 21 reach 90 % without the
paused stretches (20 of 21 by the meter).

## Checked and dropped

- **Dropping a Nav2 goal that drives into a contact learned on the way** (branch `exp-bump-stop` c1437d9, runs 52476289580 and 52486666122,
  `results/fullstack/stopab/runs.txt`). Nav2 sees a new contact only with its next costmap update and the plan after that. So the planner cancelled
  the goal, backed off a few centimetres and sent it again, and escapes no longer backed onto a known contact. 46 runs without and 46 with it,
  tactile layer with single cells in both, ten flats, living_room, test_room, test_room_low: 74 s of contact per run instead of 55 (p < 0.01). In the
  flats 90 % is reached 185 s later (p = 0.01) and four runs end at 0.22 to 0.66 (the lowest without it: 0.89). Escapes fall from 34 to 27 per run.
  Not checked, but likely: an escape that may not back onto a known contact leaves the robot pressed against the new one. The rule stays for things
  that must not be touched at all.
- **Nav2 refusing goals beside furniture** (RPP collision detection with a 0.20 m inflation radius in
  `oomwoo_one/config/navigation.yaml`). Three of four goals had aborted while four sims shared the CPU (load 14-19 on
  12 threads). With two sims, 60 of 60 random goals were reached with the stock config, no bumper contact
  (`tools/nav2_goals`, `results/nav2_goals`). No change needed; one more reminder not to overload the host.
- **`row_overlap` 0.0 in the coverage regression.** The maintainer chose it on purpose (d7f937d, reasons in the
  launch file), and the floor missed in living_room is among the chair legs, not at the seams (docs/m22).
- **Duplicate of the estimator?** yugeeklab's clean-and-map node keeps its own belief (`~/covered_belief`) while it
  maps. `coverage_planner` is told from outside, so the two don't overlap.
- **Lost localization as the reason why flats stay dirty.** AMCL is more than 0.5 m off for over 30 s in one go in 4 of
  the 40 base1 apartment runs, and one of those reaches 90 % anyway. Of the 36 that keep their pose only 13 do
  (`bench/fullstack/loc_loss.py`). What ends runs in flats is wedging, not the pose.
