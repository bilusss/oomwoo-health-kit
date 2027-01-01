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

## The dock cycle (`dock-cycle` aeb33b3, on `planner-next-job`)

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
