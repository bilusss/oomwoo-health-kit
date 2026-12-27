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

## Tactile layer, last confirmation (tac4 run 49177611748, tac4seq 49177659064, build f6582ee)

- test_room_low (boxes under the LiDAR): reactive 2/6 -> 6/6, contact 211 -> 23 s; nav2 2/4 -> 4/4, 156 -> 23 s.
- living_room 2/4 off against 1/4 on (one wedge at 0.557). Apartments 5/10 off (mean 0.775) against 4/10 on (0.652),
  with a third of the contact.
- Map kept over 5 cleanings: contact with the boxes 19.9 -> 0.2 s (median) by the 4th; coverage 0.92-0.95 against 0.96.
- It helps only with things the LiDAR can't see, and in a flat it costs coverage. Not a PR now.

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

## Running when this was written

- est2 (run 52143069071): the planner fed by the meter against the estimator (9e4d1f4), test_room, living_room and the
  ten apartments.
- esc4 (run 52143071707): `jazzy` 71a81fd against the straight escape and bumper reflex (d562e55), the ten apartments.
- esc5 (run 52144549760): d562e55 with `max_escapes` 25 against 100, the ten apartments, reactive.

## Checked and dropped

- **Nav2 refusing goals beside furniture** (RPP collision detection with a 0.20 m inflation radius in
  `oomwoo_one/config/navigation.yaml`). Three of four goals had aborted while four sims shared the CPU (load 14-19 on
  12 threads). With two sims, 60 of 60 random goals were reached with the stock config, no bumper contact
  (`tools/nav2_goals`, `results/nav2_goals`). No change needed; one more reminder not to overload the host.
- **`row_overlap` 0.0 in the coverage regression.** The maintainer chose it on purpose (d7f937d, reasons in the
  launch file), and the floor missed in living_room is among the chair legs, not at the seams (docs/m22).
- **Duplicate of the estimator?** yugeeklab's clean-and-map node keeps its own belief (`~/covered_belief`) while it
  maps. `coverage_planner` is told from outside, so the two don't overlap.
