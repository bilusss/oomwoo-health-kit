# M32 (2027-01-02): the wheels slip, and the simulation did not say so

The regression runs on an odometry that knows everything (`odom_source:=ground_truth`): it reports the true motion even while
the wheels spin against a sofa. With the odometry of the wheels, which the robot model also has (`robot_wheels`), cleaning
falls apart. This is how I found it, and what helps.

## How it came up

seek2 (M31) counted 314 alarms "the robot is lost" in 16 dock cycles. In 96 % of them AMCL was less than 30 cm off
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

The same as on the ideal odometry. Both changes together are the branch `amcl-pushed-sideways` d815e9c.

