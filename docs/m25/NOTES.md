# M25/M26: tactile layer v2 (ros2-tools branch tactile-v2, acc2a5a)

What changed against v1 (76b3f51) and why: docs/sd/NOTES.md, "Contact rules on the recorded contacts". In short:
the map explains a contact when it has an obstacle within 0.05 m of the bumper half that fired (v1: the estimate
within 0.10 m of the map), contacts are placed along the heading (v1: along the last 0.5 s of motion), a contact the
robot centre comes within 0.06 m of is forgotten, and bump_map draws /bump_map/costmap (grid with /map's geometry) for a
Nav2 StaticLayer (global costmap use_maximum: true) that the planner reads too.

## m25gh (sim-ab run 47063586445): v2 on vs off, same build

| label | build | runs | reached 90 % | eff@90 med | contact s med | escapes | skips | t90 med |
|---|---|---|---|---|---|---|---|---|
| lr_reactive | tactile | 6 | 5 | 0.502 | 16.6 | 10 | 8 | 414 |
| lr_reactive | off | 6 | 4 | 0.504 | 23.4 | 14 | 12 | 418 |
| tl_reactive | tactile | 8 | 6 | 0.715 | 32.5 | 24 | 26 | 643 |
| tl_reactive | off | 8 | 4 | 0.689 | 168.3 | 25 | 41 | 808 |
| tl_nav2 | tactile | 6 | 5 | 0.760 | 24.0 | 16 | 16 | 782 |
| tl_nav2 | off | 6 | 3 | 0.694 | 197.9 | 25 | 46 | 1017 |

- v1 in the same protocol (m23gh): tl_reactive on 7/8, 19.9 s, 12 escapes, 10 skips; tl_nav2 on 6/6, 20.1 s.
  v2 touches the boxes more: 40.3 s per run (mean), 60 % of it within 0.25 m of an earlier contact
  (`repeat_contacts.py`), against v1's 30.3 s, 44 %.
- Why (`contact_rules.py ... --map test_room.yaml`): every box contact is kept by every rule; along the heading the
  estimate is a median 0.019 m from the true point (along the approach 0.120 m). The accurate estimate's disc covers
  less of a box face than v1's scattered ones, so the robot touches the face again a little further along.
  Candidate fix on branch tactile-v2-join (49c0b71): join two contacts closer than the robot's diameter (0.35 m) in
  the costmap; no usable gap is closed, and two touches of one face are that face.
- living_room: v2 does not get in the way (5/6 vs 4/6 reach 90 %, contact 16.6 vs 23.4 s). On this machine v1 did:
  M23 local, lr_reactive reached 90 % in 2/10 with the layer against 8/10 without (M25 local repeats it with v2).

## m26gh (sim-ab run 47063591254): v2, the tactile map kept vs fresh, test_room_low reactive, 4 x 5 cleanings

| cleaning | kept: reached 90 % | contact s (boxes) | t90 | fresh: reached 90 % | contact s (boxes) | t90 |
|---|---|---|---|---|---|---|
| 1 | 4/4 | 26.5 (24.9) | 606 | 4/4 | 24.4 (21.3) | 584 |
| 2 | 3/4 | 10.9 (7.5) | 530 | 4/4 | 31.4 (25.9) | 657 |
| 3 | 4/4 | 6.2 (5.5) | 545 | 3/4 | 38.6 (26.7) | 622 |
| 4 | 4/4 | 2.9 (1.6) | 525 | 4/4 | 28.0 (23.0) | 616 |
| 5 | 4/4 | 1.7 (1.0) | 507 | 3/4 | 31.3 (21.6) | 593 |

- Kept: 19/20 reach 90 %, contact with the boxes falls to about 1 s by the 5th cleaning (v1, M24: 0.6 s), t90 about
  85 s shorter than fresh from the 2nd cleaning on. Forgetting does not undo the kept map here: the boxes do not move.
