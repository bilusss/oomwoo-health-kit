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
