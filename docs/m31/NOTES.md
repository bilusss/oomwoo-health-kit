# M31 (2027-01-01): job after job, home to charge, and a robot that finds its dock

Three branches of the fork bilusss/oomwoo-ros2-tools, one on top of the other, and a small bug fix below them. Runs on
GitHub Actions (fork branch `exp-ab`) unless it says "local". Summaries are in `results/fullstack/<batch>`.

## The next job (`planner-next-job` 085026a, on `planner-pause-resume`)

`~/start` after `done` or `cancelled` begins a new job: everything that belongs to one job is set in `_new_job()`, and the
planner has the coverage source forget the last one (`reset_coverage`, offered by `coverage_meter/reset`).

jobs2 (run 53154891549): 12 simulations with four jobs in a row each: a whole one, one cancelled at 40 %, two more whole
ones. `python3 bench/fullstack/jobs_summary.py results/fullstack/jobs2`:

| world, executor | runs | first job: coverage, 90 % reached | later whole jobs: coverage, 90 % reached |
|---|---|---|---|
| test_room, reactive | 2 | 0.981, 2/2 | 0.976, 4/4 |
| test_room, nav2 | 2 | 0.970, 2/2 | 0.973, 4/4 |
| living_room, reactive | 4 | 0.910, 4/4 | 0.821, 7/8 |
| living_room, nav2 | 4 | 0.907, 4/4 | 0.903, 5/8 |

- All 48 jobs began (1.4 s from `~/start` to the first movement, at most 3.6 s), saw an empty grid first and came to an end.
- One later job ended at 0.17. The robot began it between two pieces of furniture, drove into the same leg 25 times and had
  no escapes left. That is the trap of `docs/m29` ("What still fails"), which the branches `escape-straight-back-and-reflex`,
  `escape-cap-100` and `bump-map-layer` are about. Nothing in the way the job began explains it. Without that job the living_room
  average is 0.915.
- A job that begins where the last one ended begins in worse places than the regression does. With the dock cycle the robot
  starts from the dock.

## The nook (`plan-from-a-nook` 8f62fda, on jazzy)

Found by a fourth job in the living_room that never moved: "no waypoints yet; will retry" for ever. Between the legs of a
table the grown obstacles leave the robot a nook of a few cells, too small to sweep, and the planner looked no further than
the nook. 6.7 % of the free floor of the living_room is like that, 0.7 to 4.4 % in the ten flats, 0 in the test_room. Now it
takes the largest part of the same open floor if that is more than ten times as large as the nook.

## The dock cycle (`dock-cycle` 266b079, on `planner-next-job`)

`dock_cycle` hands the robot from the coverage planner to Nav2 to `dock_drive` and back; `battery_sim` charges only while the
robot really touches the contacts. Worlds: `test_room_dock` (in the branch) and the ten flats with the big dock in place of
their small one (`worlds/sd/*/…_dock.*`, `bench/worldgen/add_dock.py`).

dock2 (run 53154953448, build 2f0732f): 16 whole cycles. Battery 20 times as fast as a real one, so a flat needs 2 to 9
charges. `python3 bench/fullstack/dock_summary.py results/fullstack/dock2`:

- 88 trips home, 86 ended in the dock, 80 of them at the first try. 53 s in the median, 428 s the longest.
- At most 10 mm off the centre of the bay (it allows 25), 1.6 mm in the median, at most 1.1 degrees.
- Coverage in the flats 0.84 on average, one run each. `jazzy` without a dock: 0.71 (four runs each). Better in eight of
  ten flats; a trip home also takes the robot out of a place where it is stuck.
- The regression script (`deploy/run_dock_regression.sh`) in a fresh container, local: 2 of 2 passed, 98 %, two charges, 14
  minutes each.

The two trips that failed:

- 4a785828 at (1.06, -1.03): jammed between two legs that are as far apart as the robot is wide, with free floor behind it.
  Nav2 kept pushing for 330 s and did not back off.
- f9cb46b7 at (-2.75, 3.47): AMCL was half a metre off, and Nav2 planned from a place where the robot was not. The same run had
  two `DOCK_NOT_FOUND` before.

Both are what the next branch is for.

## The lost robot (`dock-search`, on `dock-cycle`)

The dock-cycle request asks for it ("find the dock when it is lost and relocalization has already failed"), and
`kidnap_recovery` announces it in its log, but nobody had written it.

- `dock_search`: needs no map and no pose. It draws a small map of its own from the scans and the odometry, keeps which way
  every piece of wall faces, and turns its tail (that is where the receivers are) to each of them from in front, until the
  dock's beacon is in view.
- `dock_cycle` uses it when `kidnap_recovery` has given up, and when Nav2 did not get the robot home in three tries. In the
  dock a lost robot is told its pose (`/initialpose`), and a robot that was not lost remembers where the dock stands now.
- `ir_beacon_sim` lets furniture hide the beacon now; it used to shine through walls.

In 2D (`bench/dock/search_rig.py`, the ten flats cut at the height of the LiDAR and of the body, ten random starts each):

| odometry | dock found | time, median | longest |
|---|---|---|---|
| exact | 100 of 100 | 110 s | 646 s |
| 3 % off | 100 of 100 | 104 s | 860 s |
| 8 % off | 99 of 100 | | |

`dock_search` hands over to `dock_drive` within 1.15 m of the beacon: in the maintainer's own rig every docking from 0.95 to
1.25 m worked at 0 to 40 degrees off the axis, 20 of 22 from 0.80 m, and from 1.4 m on it gets worse.

seek2 (run 53165353801, build afc474c). In `s<flat>` the relocalization is made to fail (`match_score_ok:=2.0`), the robot is
carried to eight places of a flat one after the other, and its pose on the map is spoilt
(`tools/seek_probe.py`, `bench/fullstack/seek_summary.py`):

- 79 of 80 times it found the dock and ended in it, 76 times with the first search. 102 s in the median, nine of ten
  within 323 s, 615 s the longest. At most 5.8 mm off the centre of the bay.
- d41feb2e, place 4: not found within 1800 s, although it kept driving (126 m). The same place worked in the local run.
- f9cb46b7, places 1 and 2, and 4a785828, place 2: found, but `dock_drive` then lost the dock and stood still until
  `dock_cycle` gave up after 180 s. Of 111 recorded dockings 101 had no gap in the fixes, 3 gaps ended within 5 s, one after 52 s,
  and three never did. `dock_drive` now gives up after 15 s (7a9ce2a).

`a<flat>_r` are 16 more dock cycles, now with `kidnap_recovery` and `dock_search` running (`dock_summary.py`): 116 trips home,
115 ended in the dock, 95 of them at the first try, mean coverage 0.88.

seek3 (run 53211210418, build 2851df5): the same again on the maintainer's `localization_manager`, which took the place of
`kidnap_recovery` in `jazzy` and names `dock_search` as its fallback. 80 searches with the relocalizer made to fail, 16 dock
cycles:

- 79 of 80 searches ended in the dock, 76 with the first search. 131 s in the median, nine of ten within 350 s, 940 s the
  longest. At most 7.4 mm off the centre of the bay.
- The one that did not: the probe carried the robot out of the dock and sent `~/dock` 2 s later. `dock_cycle` was still
  `docked` and answered that it was there already; when it noticed that the contact was gone, it had forgotten the command
  and waited for a start. It remembers the command now (f1a743b).
- 141 trips home, 139 ended in the dock, 121 at the first try, 44 s in the median, 782 s the longest, at most 9.9 mm off.
- Two gave up, both jammed between furniture: 4a785828 at (2.2, -3.1), f9cb46b7 at (-0.6, -4.4). In the second one that was
  the end of the job at 23 %.
- Coverage 0.86 as the mean of ten flats (0.56 to 0.95 without the jammed run).

Local, in Gazebo (`results/fullstack/seek1`): kidnapped at 120 s and relocalized, cleaning again 3 s later, 98.3 %. Kidnapped
twice with the relocalization made to fail: found its dock both times, was told its pose there, went on, 98.3 %. Eight places in
d41feb2e: 8 of 8.

Found on the way, both fixed:

- In the dock the map can be wrong by more than the way out. `dock_cycle` then took the robot for being out already, but it was
  still charging, so it began to leave again, for ever, without moving. Never seen in 204 trips, but a test shows it. The
  wheels measure the way out now (b7a6e0d).
- After `/initialpose` TF goes on showing the old pose for 5 s: AMCL dates `map -> odom` into the future by its
  `transform_tolerance`, and `nav2_params.yaml` sets that to 5 s. With a full battery the planner got the robot back before that.
  `dock_cycle` waits for it now (9e06939). The probe measured after 4 s, so `off_after` in seek1 and seek2 often is the old error.

## What these runs say about the localization

- `bench/fullstack/lost_alarms.py results/fullstack/seek2`: nobody carried the robot away in the 16 dock cycles, but
  `kidnap_recovery` said 314 times that the pose was lost. The true error then was 8 cm in the median, and below 0.3 m in 98 %.
  It throws the good pose away, looks for it all over the map, and 70 times it did not find it again. Flat 43f2fe58 had 24 to 35
  alarms in two hours and never finished for that reason.
- `bench/fullstack/tf_lag.py results/fullstack/base1` rebuilds the pose that Nav2 saw in 48 runs of jazzy: with the 5 s it is
  more than 10 cm off for 18 % of the time, with 1 s it would be 13 %; within 10 s of a contact 34 % and 23 %.

- `localization_manager` in seek3: 703 alarms in 16 runs, the true error 12 cm in the median, below 0.3 m in 80 % and above 1 m in
  4 %. It finds the pose again in 647 cases and gives up in 41. Each alarm stops the robot for 5 to 70 s. One run was really
  lost for more than a tenth of its time (9f259b03, 3 to 6 m off), and that was the recovery's own doing.

All of this is the subject of `docs/m32`.
