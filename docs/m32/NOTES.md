# M32 (2027-01-02): the wheels slip, and the simulation did not say so

The coverage regression runs on an odometry that knows everything (`odom_source:=ground_truth`): it reports the true motion even
while the wheels spin against a sofa. With the odometry of the wheels, which the robot model also has (`robot_wheels`), `jazzy`
falls apart in furnished flats. This is how I found it, and what helps.

The maintainer measured the slip in August (`odom_slip`, in open floor) and runs his tests of the localization on `robot_wheels`. What
is new here is the cleaning on it, with furniture to push against.

## How it came up

seek2 (M31) counted 314 alarms "the robot is lost" in 16 dock cycles. In 98 % of them AMCL was less than 30 cm off
(`bench/fullstack/lost_alarms.py`). The alarm looks at the spread of AMCL's particles, so I looked at what spreads them:

- AMCL's `DifferentialMotionModel` knows a way ahead and a turn, and no way to the side. A robot that turns against a chair
  leg is pushed to the side. The model takes 2 cm to the side for "turn by 90 degrees, 2 cm ahead, turn back" and adds the
  noise of two large turns. Predicted variance 0.98 m², seen in the runs 1.10 to 1.17.
- That happens with the ideal odometry too. So the first change is one of settings (below).

Recordings: `tools/bag_run.sh` (scans, both odometries, the true pose) of six cleaning runs, 8 to 18 minutes each, in
`data/bags` (not in git). `bench/amcl/sweep.sh` plays one into nine AMCL nodes at once, each with its own settings; the
odometry and the noise of the LiDAR (1 cm, 5 % of the beams lost) are made on the way.

## The motion model of AMCL

Largest error in cm / seconds over 30 cm, on the ideal odometry (`results/amcl/5/*_sim.json`):

| AMCL | living_room | test_room | 43f2fe58 | 4a785828 | d41feb2e | f9cb46b7 |
|---|---|---|---|---|---|---|
| as it is: differential, alpha 0.2 | 51 / 2 | 24 / 0 | 57 / 10 | 104 / 53 | 52 / 12 | 286 / 210 |
| differential, 0.05 | 18 / 0 | 16 / 0 | 18 / 0 | 18 / 0 | 20 / 0 | 53 / 26 |
| omni, 0.2 | 15 / 0 | 38 / 4 | 19 / 0 | 18 / 0 | 80 / 17 | 63 / 86 |
| **omni, 0.05** | 8 / 0 | 15 / 0 | 11 / 0 | 11 / 0 | 10 / 0 | 11 / 0 |

(d41feb2e and f9cb46b7 with the furniture moved since the map was made.) Branch `amcl-omni-model` 618c3b5, on jazzy.

## The wheels

`bench/amcl/wheels.py`, sums over a run, against the truth:

| | time | touching something | the wheels are off by | after any 10 s, 99 % below |
|---|---|---|---|---|
| living_room | 500 s | 11 % | 5 m, 860° | 70 cm |
| test_room | 536 s | 1 % | 2 m, 240° | 36 cm |
| 43f2fe58 | 1097 s | 23 % | 33 m, 5050° | 126 cm |
| 4a785828 | 1001 s | 20 % | 24 m, 4250° | 102 cm |
| d41feb2e | 736 s | 23 % | 28 m, 1690° | 193 cm |
| f9cb46b7 | 1027 s | 16 % | 18 m, 2460° | 200 cm |

AMCL follows none of that. With the bare wheels every setting I tried loses the robot, by 1 to 19 m.

wheel1 (run 53213647352, jazzy + `odom_source` passed through the launch files, branch `sim-wheel-odometry` 5a07679), one run
per flat, coverage; in brackets the two runs of jazzy on the ideal odometry (base1):

| 01e6ff14 | 43f2fe58 | 4622525a | 4a785828 | d41feb2e | f9cb46b7 |
|---|---|---|---|---|---|
| 0.45 (0.44, 0.46) | 0.29 (0.40, 0.61) | 0.85 (0.91, 0.95) | 0.01 (0.32, 0.61) | 0.11 (0.07, 0.88) | 0.05 (0.66, 0.68) |

living_room: 0.78 to 0.90 (base1: 0.88 to 0.92), and one run of seven at 0.05. test_room: four of five as before, one at 0.17.

## scan_odometry

Branch `scan-odometry` a96a1d9 (on `sim-wheel-odometry`). A node that takes `wheel_odom` and `scan` and gives `odom` and its
transform. Every scan is compared with one kept from a moment ago (up to 20 cm and 20 degrees back): points against walls,
least squares for the way and the turn, with the word of the wheels as one more measurement that loses its weight the
further the beams disagree with it.

After any 10 s, 99 % below (`bench/amcl/odom_kinds.py`, `results/amcl/odom_kinds.txt`):

| | living_room | test_room | 43f2fe58 | 4a785828 | d41feb2e | f9cb46b7 |
|---|---|---|---|---|---|---|
| wheels | 70 cm | 36 | 126 | 102 | 193 | 200 |
| gyro for the turns, bumper: "pressed = no way ahead" | 43 | 27 | 57 | 66 | 43 | 71 |
| scan_odometry | 3.6 | 1.5 | 2.0 | 2.6 | 1.4 | 2.3 |

- No gyro and no bumper needed. My first try used both, and in the first run a robot that slid along a TV stand at 0.35 m/s
  with the bumper pressed was "standing" for two seconds: 60 cm off.
- The simulated LiDAR measures all 360 beams at once, a real one takes a turn of 0.1 to 0.2 s. `bench/amcl/turning_lidar.py`
  makes the scans again from the map, beam by beam along the true way. 99 % below 3 to 4 cm after 10 s and at most 13, if the
  driver says when each beam was measured (`time_increment`; the two drivers of the project do). Taken for a scan at once: 21 to
  32 cm.
- What does not work: a slip along a bare corridor longer than the LiDAR sees. Nothing there tells standing from driving.
- 2 ms a scan on a Ryzen 7500F. Not measured on a Raspberry Pi.

AMCL on it, largest error in cm / seconds over 30 cm (`results/amcl/5/*_node.json`):

| AMCL | living_room | test_room | 43f2fe58 | 4a785828 | d41feb2e | f9cb46b7 |
|---|---|---|---|---|---|---|
| as it is | 47 / 3 | 24 / 0 | 36 / 3 | 53 / 11 | 87 / 28 | 281 / 197 |
| omni, 0.05 | 8 / 0 | 15 / 0 | 10 / 0 | 14 / 0 | 9 / 0 | 13 / 0 |

The same as on the ideal odometry. Both changes together are the branch `amcl-pushed-sideways` 79ab58b.

## Whole runs

On GitHub, `bench/fullstack/odom_ab.py`. "AMCL" is the largest error of a run, the range over the runs.

| series | planner | odometry | AMCL's settings | flats: runs, mean coverage, 90 % reached | AMCL |
|---|---|---|---|---|---|
| omni1 | `jazzy` | ideal | as they are | 16, 0.60, 2 | 29 to 420 cm |
| omni1 | `jazzy` | ideal | omni | 16, 0.56, 2 | 8 to 33 cm |
| wheel1 | `jazzy` | wheels | as they are | 6, 0.29, 0 | lost |
| push1 | `jazzy` | wheels | as they are | 20, 0.46, 1 | 70 to 949 cm |
| push1 | new escape, reflex, 100 escapes | wheels | as they are | 20, 0.83, 13 | 25 to 500 cm |
| scan1 | `jazzy` | scan_odometry | as they are | 11, 0.71, 4 | 27 to 185 cm |
| scan1 | `jazzy` | scan_odometry | omni | 12, 0.53, 2 | 9 to 67 cm |
| real1 | best | scan_odometry | omni | 20, 0.93, **20** | 10 to 13 cm |
| real1 | best | scan_odometry | as they are | 20, 0.93, 19 | 24 to 297 cm |
| real2 | best | wheels | as they are | 10, 0.91, 7 | 25 to 80 cm |
| real2 | best | ideal | omni | 10, 0.93, 10 | 8 to 14 cm |

- "best" is `exp-tactile-forget`, the planner with all the changes of mine that wait for a PR (`docs/m29`), in all ten flats. The rows with
  `jazzy` are six of them, with the hard ones, so their means are lower than that of ten flats in `docs/m29`.
- The planner matters most. With the best one even the bare wheels do: when a bumper touches, it stops, so the wheels have
  little time to spin. `bench/fullstack/slip.py`: in ten flats the wheels of `jazzy` count 11.6 m too many in 105 m (push1), with the new escape,
  the reflex and 100 escapes 5.1 m in 216 m (push1), with the best planner 2.6 m in 249 m (real2). What is left is settled by the LiDAR and the omni model: then all 20 runs reach 90 %, as on the ideal odometry.
- In test_room and living_room omni1 has 15 to 63 cm with the settings of now and 8 to 15 cm with omni; living_room with the
  reactive executor ends at 0.90 to 0.92 instead of 0.88 to 0.91.
- A good pose alone does not clean a flat. `jazzy` stops for good after 25 escapes, and a robot that knows exactly where it is drives
  into the same trap 25 times in a row. That is why the two rows with omni have the lower means.

## slam_toolbox

The localizer that the maintainer compares with AMCL (`mapper_params_localization.yaml`). `bench/amcl/slam.sh` makes the pose graph from
one recording and plays another one into it. Largest error in cm / seconds over 30 cm:

| loop closing, odometry | living_room, his map | living_room | 43f2fe58 | 4a785828 | d41feb2e | f9cb46b7 |
|---|---|---|---|---|---|---|
| on (as it is), ideal | 12 / 0 | 231 / 50 | 633 / 80 | 194 / 48 | 5 / 0 | 875 / 415 |
| on, wheels | 17 / 0 | 232 / 43 | 825 / 481 | 257 / 121 | 6 / 0 | 858 / 385 |
| on, scan_odometry | | 12 / 0 | 760 / 310 | 191 / 69 | 6 / 0 | 895 / 458 |
| off, ideal | 30 / 1 | 9 / 0 | 6 / 0 | 16 / 0 | 5 / 0 | 17 / 0 |
| off, wheels | 27 / 0 | 9 / 0 | 9 / 0 | 222 / 308 | 6 / 0 | 526 / 184 |
| off, scan_odometry | | 10 / 0 | 13 / 0 | 15 / 0 | 6 / 0 | 17 / 0 |

- With loop closing it jumps by 2 to 9 m in four of my five maps, also on the ideal odometry: it takes one place for another and bends the
  graph. In localization mode there is nothing to close, the map is done. On the maintainer's own map it does not happen, and there the
  error is smaller with loop closing.
- Without it, it holds the pose on everything but the bare wheels, and even on these in three of five.
- Replays only: nobody has cleaned on its pose yet.

## The relocalizer in a flat

In seek3 (`docs/m31`) `localization_manager` and `global_relocalizer` ran for 20.9 hours of cleaning in ten flats.
`python3 bench/fullstack/recovery.py`:

- 703 alarms, 34 an hour, three of four within 10 s of a contact. The pose in TF, which the quality is measured with, was 18 cm and
  3.9 degrees off in the median, AMCL's own 12 cm and 2.2 degrees. In a third of the alarms AMCL was right again and TF still showed
  the old pose: `transform_tolerance` is 5 s, and a correction gets through that much later.
- The matcher is right: 848 of 849 answers name the place where the robot was when the match began, 2 cm off in the median.
- But a match took 16 s in the median, 42 s at the 90th percentile and 94 s at most, on a runner with the simulation beside it. When
  the answer came, the robot was more than 0.3 m from there in 58 of 707 commits, and more than 1 m in 30. All 37 commits
  that left AMCL more than half a metre off are of this kind. AMCL means to add the odometry since the stamp of an `/initialpose`, but
  it asks TF for `now()`, which TF does not have yet: 829 of 906 poses were taken as they were.
- After a wrong commit there was no second alarm, because the manager waits for a good quality first. One robot kept a pose up to 6.6 m
  off for 389 s, and later for 439 s. In all 46 minutes, 3.7 % of the time.

Branch `relocalizer-long-beams` be7f311 (also the crash on beams over 8.85 m, `docs/m31`): the same match in numpy batches, the pose
moved on by the odometry, and another look when a commit has not helped after 10 s. 120 recorded scans, old and new, this PC
(`bench/amcl/reloc_speed.py`), median and longest in s:

| | living_room | 43f2fe58 | 4a785828 | d41feb2e | f9cb46b7 |
|---|---|---|---|---|---|
| old | 0.85, 1.4 | 4.3, 7.8 | 3.3, 7.9 | 2.0, 4.3 | 5.3, 8.8 |
| new | 0.09, 0.14 | 0.47, 0.61 | 0.39, 0.79 | 0.20, 0.37 | 0.52, 1.0 |

The same pose and the same score in all 240 matches. 119 of the 120 poses are right (2 cm off in the median); the wrong one has a confidence
of 0.01 and is refused.

