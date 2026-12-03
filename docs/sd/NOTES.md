# Furnished apartments (worlds/sd): GitHub Actions runs

Worlds: `worlds/sd` (README there: source, rules, suite). Summary per run: `python3 bench/fullstack/sd_summary.py SUB
jazzy,tactile`. Arms: jazzy = upstream 7ca8ef5; tactile = `tactile-obstacle-layer` 76b3f51 with `tactile:=true`.
One reactive run per apartment and arm; the runs get 5400 s of sim time, and the runner ends a run after 180 s
without coverage gain (plateau).

## sd1 (run 47024917147, kit 122eae2): the first worlds were unfair

12 of 20 runs finished before I cancelled the rest. 10 of the 12 ended on a plateau at 13-48 % coverage, in both arms:

| world | jazzy | tactile |
|---|---|---|
| sd_9a72d277 (45 m2) | 0.873 sweep complete, contact 203 s (desk 78) | 0.887 sweep complete, contact 48 s |
| sd_d41feb2e (47 m2) | 0.480 plateau (wedged on a shoe pair, 134 s) | 0.129 plateau (dining chairs) |
| sd_4622525a (55 m2) | 0.479 plateau (shoe pair, 144 s) | 0.933, 90 % at 941 s |
| sd_01e6ff14 (65 m2) | 0.466 plateau (dining chairs, 184 s) | cancelled |
| sd_c75a7f14 (70 m2) | cancelled | 0.470 plateau |
| sd_4a785828 (89 m2) | cancelled | 0.272 plateau |
| sd_9f259b03 (92 m2) | cancelled | 0.222 plateau |
| sd_ac7ce973 (99 m2) | 0.352 plateau (between a chair and a door leaf) | cancelled |
| sd_f9cb46b7 (101 m2) | 0.200 plateau (office chair base 219 s, toys 55 s) | 0.231 plateau |

What stopped the robot, from the traces (`bench/fullstack/sd_summary.py`, positions where it stayed for good):

- Static shoe pairs (6 cm): the robot stalled on them for good, not even turning (sd_d41feb2e: from 490 s to the end
  at one pose, commanded 0.13 m/s and 0.4 rad/s, the bumper on `shoes_1` the whole time). A real robot pushes
  shoes away.
- Five-arm office chair bases (arms at 5-8.5 cm, under the LiDAR): minutes of contact. A real office chair rolls.
- Door leaves standing square to the wall in the middle of a room, next to dining chairs: a pocket the robot
  wedged in.
- Each run spent the escape budget (25), then could only skip waypoints until the plateau rule ended it.

Already visible: where the robot does get around, the tactile layer cuts the contact time several-fold (203 -> 48 s,
292 -> 37 s), and in sd_4622525a it turned a shoe-pair wedge into a completed run.

Fixes (kit 6d75847, 4e6108c): light things are free bodies with real mass and floor friction 0.3 (shoes, toys, bags,
baskets, bowls, scale, bins, umbrella stands, bean bags), office chairs roll (10 kg, caster friction 0.03), and door
leaves open until they rest on a wall (about 170 degrees) or on the first thing in their way. Dining chairs stay
static: they are a real trap, and the robot cannot push 5 kg on felt pads.

## sd1b (run 47027676997, kit 6d75847: light things pushable, doors resting on walls; office chairs still static)

| world | jazzy cov | t90 | contact s | tactile cov | t90 | contact s |
|---|---|---|---|---|---|---|
| sd_9a72d277 (45 m2) | 0.931 | 653 | 71 | 0.898 sweep | - | 44 |
| sd_d41feb2e (47 m2) | 0.860 sweep | - | 274 | 0.118 plateau | - | 11 |
| sd_4622525a (55 m2) | 0.916 | 874 | 137 | 0.664 plateau | - | 37 |
| sd_01e6ff14 (65 m2) | 0.462 plateau | - | 247 | 0.914 | 1281 | 103 |
| sd_c75a7f14 (70 m2) | 0.477 plateau | - | 210 | 0.899 sweep | - | 150 |
| sd_4a785828 (89 m2) | 0.507 plateau | - | 255 | 0.636 plateau | - | 72 |
| sd_9f259b03 (92 m2) | 0.950 | 1536 | 201 | 0.898 sweep | - | 76 |
| sd_43f2fe58 (95 m2) | 0.612 plateau | - | 293 | 0.614 plateau | - | 57 |
| sd_ac7ce973 (99 m2) | 0.959 | 1406 | 141 | 0.954 | 1356 | 60 |
| sd_f9cb46b7 (101 m2) | 0.136 plateau | - | 105 | 0.145 plateau | - | 16 |

- Most runs now end their sweep near 0.9; 4/10 jazzy and 2/10 tactile runs reach 90 % (three tactile runs end at
  0.898-0.899). One run per cell, so arm differences per apartment are noise; the contact time is not: tactile
  median ~60 s vs jazzy ~225 s.
- What still ends runs early (where the robot stayed for good, `scratchpad stuck.py` logic, same as sd1):
  - real traps: under the round pedestal table between chair legs, on the 3 cm base plate (sd_01e6ff14 jazzy);
    between two legs of a TV unit on legs (0.30 m gap, sd_4a785828 jazzy); a 6 cm toy under the robot
    (sd_f9cb46b7 jazzy); the five-arm base of a static office chair (sd_43f2fe58 jazzy; chairs roll since 4e6108c);
  - planner loops with the robot free to move: touching a door-jamb corner with the escape budget spent, skipping
    every waypoint until the plateau rule (sd_c75a7f14 jazzy: the whole south half of the flat never visited);
    oscillating between two points in a kitchen after its contacts with a bin it had pushed away were kept as
    obstacles (sd_d41feb2e tactile). The second one is the tactile layer's missing decay: a pushed object leaves
    phantom contacts.
