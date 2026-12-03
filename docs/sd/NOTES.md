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

### Correction: why sd_d41feb2e tactile ended at 0.118

The trace says more than the summary above. 77-120 s: the robot had pushed the bin east and sat where the bin had
been, boxed in by the contacts it had left on the bin's west face (0.3 m away, kept as obstacles). 150-330 s: it
went back and forth between (-1.21, 2.92) and (-1.47, 2.78), skipping every waypoint east of the door jamb: its
contacts with the jamb corner and the door leaf, both on the map, were placed more than 0.10 m from the mapped cells,
counted as new obstacles, and closed the 0.55 m passage for the planner and for Nav2.

## Contact rules on the recorded contacts (bench/fullstack/contact_rules.py)

Every contact of the 40 sd1/sd1b runs (10 apartments x 2 arms x 2 batches; the recorder logs the Gazebo contact point and the touched collision
in every run), replayed through bump_map's registration (fresh 0.3 s, refractory 0.8 s, left/right/both). Truth: a
contact is "mapped" when its true point is within 0.075 m of an occupied/unknown cell of the run's map (5120 contacts),
else "unmapped" (2189: desks' and coffee tables' legs under the scan plane, lamp bases, toys, the scale, shoes).
Percentages kept as new obstacles:

| rule | pose | mapped kept (phantoms) | unmapped kept (the point of the layer) |
|---|---|---|---|
| est10: estimate along the approach, dropped within 0.10 m of the map (tactile-obstacle-layer) | truth | 49.4 % | 97.4 % |
| est10h: the same, estimate along the heading | truth | 16.7 % | 96.3 % |
| arc5: dropped when the map has an obstacle within 0.05 m of the bumper half that fired | truth | 8.4 % | 96.6 % |
| est10 | AMCL | 49.0 % | 81.5 % |
| est10h | AMCL | 29.9 % | 79.3 % |
| arc5 | AMCL | 19.6 % | 77.7 % |

- The approach direction (motion over the last 0.5 s) is more than 30 degrees off the heading at 31 % of the contacts
  and more than 90 at 7 %: the robot is turning or backing when the bumper fires. Estimate to true point (unmapped
  contacts, true pose): along the approach median 0.087 m, p90 0.212; along the heading 0.068, p90 0.128.
- AMCL sits about (-0.02, -0.025) m from the true pose in every apartment run, and in living_room/test_room on GH
  too: nav2_amcl puts a cell's centre on its corner (navigation2 issue #6833, open since 2026-11-20). With that bias
  taken out (`--pose amcl_nobias`) arc5 keeps 17.1 % / 79.7 %; the rest is AMCL's noise (median 0.05 m).
- Result: tactile-v2 (ros2-tools fb1ae0f): bump_map places contacts along the heading (`place_along`), decides
  "explained" with the arc rule at registration pose, forgets a contact the robot centre comes within 0.06 m of
  (`clear_radius`: a pushed bin's contacts go once the robot drives on), and publishes /bump_map/costmap (grid with
  /map's geometry) for a Nav2 StaticLayer, so forgotten contacts leave the costmap; the planner reads the same grid.

## sd2 (run 47030683983, kit 881190c): tidy vs lived-in, jazzy vs tactile v1 (76b3f51)

Office chairs roll since 4e6108c. Tidy (`_t`) = the same flat with nothing loose on the floor (no shoes, toys, bags,
baskets, bowls, scale, umbrella stand, bean bag) and its own map. One reactive run per cell.

| arm | lived-in: reached 90 % | contact s, median | tidy: reached 90 % | contact s, median |
|---|---|---|---|---|
| jazzy | 3/10 | 188 | 4/10 | 223 |
| tactile v1 | 4/10 | 47 | 3/10 | 68 |

- Tidying up did not help either arm: what stops jazzy is furniture, not loose things. Where jazzy ended parked for
  good (scratchpad stuck.py): under the round pedestal table between the chairs (sd_01e6ff14, both variants), between
  the legs of the TV unit (sd_4a785828, both), wedged by the sofa and the armchair (sd_f9cb46b7, both), at the floor
  lamp's base (sd_9f259b03 tidy), at a rolling office chair (sd_43f2fe58 lived-in: it rolls, but the robot still
  ends up on its base), against walls with the escape budget spent (sd_43f2fe58 tidy, sd_4622525a lived-in).
- Tactile v1 cuts contact time to a quarter but ends 6/20 runs on a plateau with little contact (sd_9a72d277 0.380,
  sd_d41feb2e tidy 0.118 again, sd_f9cb46b7 0.138/0.313, sd_c75a7f14 tidy 0.456, sd_9f259b03 0.571): planner loops
  around phantom obstacles, the failure contact_rules.py traced to the 0.10 m rule (above). That is what v2 is for.
- One run per cell: the per-apartment differences are mostly noise; the contact time is not.
