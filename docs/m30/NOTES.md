# M30: how far off is the robot's own position? (2026-12-29)

`bench/amcl/replay.py` plays one recorded run (scans and wheel odometry, 8 min in test_room, reactive executor) to several AMCL nodes at once and
compares their poses with the true ones. `bench/amcl/run.sh BAG OUT.json "name: param=value ..."`. The same input gives the same answer every time.

| setting (the rest as in sim_bringup.launch.py) | median | 90 % | max | heading, median |
|---|---|---|---|---|
| as it is: alpha1..5 0.2, sigma_hit 0.2, update every 0.15 m | 6.5 cm | 13.0 | 26.1 | 0.96 deg |
| alpha 0.05 | 4.9 | 9.0 | 13.5 | 0.66 |
| alpha 0.02 | 4.3 | 7.8 | 10.7 | 0.60 |
| alpha 0.005 | 4.1 | 6.8 | 9.8 | 0.73 |
| alpha 0.02, update every 0.05 m / 0.05 rad | 3.6 | 5.9 | 8.6 | 0.41 |
| alpha 0.02, beam model instead of likelihood_field | 3.2 | 4.8 | 7.2 | 0.35 |
| alpha 0.02, 360 beams | 4.0 | 8.4 | 14.2 | 0.60 |
| alpha 0.02, sigma_hit 0.3 / 0.5 | 4.7 / 6.0 | 8.1 / 8.3 | 11.3 / 12.9 | 0.76 / 0.82 |
| sigma_hit 0.1 (alpha 0.2) | 9.0 | 17.3 | 28.7 | 1.03 |

- In all of them the mean error is (-2.5, -2.5) cm in the map frame: half a cell. That is a known bug of nav2_amcl with an open fix
  (ros-navigation/navigation2 issue 6833, PR 6838). Nothing for us to do but wait; it is not about OOMWOO.
- The rest is the noise AMCL assumes for the odometry: alpha 0.2 means 7 cm of doubt after 15 cm of driving.

Not known yet: whether a smaller alpha still finds the way after a slip or a bump (this run had few), in furnished flats, and for the
relocalization, and whether the coverage gets better at all. One run in one room is no reason for a PR.
