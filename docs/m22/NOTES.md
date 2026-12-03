# M22: pass lattice v3 (keeps the per-cell plan's cells and order) with row_overlap 0.1, vs jazzy

Arms: lattice = oomwoo-ros2-tools `coverage-row-lattice` 0fae257 (v3 + `row_overlap` passed through the regression
launch), run with `row_overlap:=0.1`; jazzy = 7ca8ef5. Summary: `python3 bench/fullstack/m20_lattice_ab.py SUB
lattice,jazzy`. Figures `plans_jazzy_v2_v3.png`, `hotspot_*_v2.png`: why v2 was replaced (it re-ordered cells and
crossed the room between passes).

With overlap 0 (results `m22_ov0`, `m22gh_ov0`) v3 leaves seams: 1/12 living_room runs reach 90 % on GitHub Actions.

## Local (M22b, this PC, results/fullstack/m22)

| label | build | runs | reached 90 % | coverage | eff@90 med | t90 med |
|---|---|---|---|---|---|---|
| lr_reactive | lattice | 10 | 6 | 0.882-0.929 | 0.585 | 368 |
| lr_reactive | jazzy | 10 | 5 | 0.892-0.917 | 0.477 | 452 |
| lr_nav2 | lattice | 6 | 2 | 0.876-0.908 | 0.573 | 494 |
| lr_nav2 | jazzy | 6 | 3 | 0.886-0.924 | 0.452 | 570 |
| tr_reactive | lattice | 4 | 4 (4 pass) | 0.922-0.984 | 0.867 | 396 |
| tr_reactive | jazzy | 4 | 4 (4 pass) | 0.978-0.985 | 0.899 | 391 |
| tr_nav2 | lattice | 4 | 4 (4 pass) | 0.965-0.982 | 0.884 | 646 |
| tr_nav2 | jazzy | 4 | 4 (4 pass) | 0.966-0.974 | 0.905 | 630 |

## GitHub Actions (m22gh2, run 46999321099)

| label | build | runs | reached 90 % | coverage | eff@90 med | t90 med |
|---|---|---|---|---|---|---|
| lr_reactive | lattice | 12 | 3 | 0.827-0.939 | 0.590 | 369 |
| lr_reactive | jazzy | 12 | 9 | 0.860-0.918 | 0.488 | 451 |
| lr_nav2 | lattice | 8 | 1 | 0.863-0.910 | 0.582 | 473 |
| lr_nav2 | jazzy | 8 | 7 | 0.897-0.917 | 0.493 | 520 |
| tr_reactive | lattice | 4 | 4 (3 pass) | 0.927-0.986 | 0.849 | 434 |
| tr_reactive | jazzy | 4 | 2 (2 pass) | 0.858-0.983 | 0.904 | 391 |
| tr_nav2 | lattice | 4 | 4 (4 pass) | 0.951-0.982 | 0.883 | 642 |
| tr_nav2 | jazzy | 4 | 4 (4 pass) | 0.967-0.977 | 0.905 | 630 |

## Reading

- When the lattice reaches 90 % in living_room it gets there sooner and on a shorter path (efficiency 0.58-0.59 vs
  0.45-0.49, 159 planned waypoints vs 238), but on GitHub Actions it reaches 90 % far less often than jazzy (4/20 vs
  16/20); locally the two are even (8/16 vs 8/16). The same build, so the difference is the platform's timing: the
  lattice has less slack for it.
- In test_room it passes, at slightly lower efficiency than jazzy (0.85-0.88 vs 0.90).
- Where the floor is left (`bench/fullstack/miss_runs.py m22gh2 lr_reactive <living_room.yaml> out.png lattice,jazzy`,
  `miss_lr_reactive_gh.png`): not seams on open floor. Both arms miss the floor among the chair and table legs; the
  lattice misses more of it (cells missed in at least half the runs: 1.37 vs 1.15 m2; mean missed share 0.111 vs
  0.100), jazzy more along the right wall. So the lattice's loss is in clutter, which the furnished apartments
  (worlds/sd) have plenty of: test it there before any change.
- Not ready for upstream; the PR draft stays held.
