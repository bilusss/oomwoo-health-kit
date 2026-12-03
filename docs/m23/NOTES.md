# M23: tactile obstacle layer, on vs off (GitHub Actions, 2026-12-02/03)

Branch `tactile-obstacle-layer` 5796a04 (fork bilusss/oomwoo-ros2-tools; the branch was then squashed to 76b3f51, same
tree), same build on both arms; only the launch flag
differs: inst 1 `tactile:=true`, inst 2 `tactile:=false`. One headless run per GitHub-hosted runner (ubuntu-24.04,
4 vCPU), workflow `sim-ab.yml` on the fork's `exp-ab` branch, recorder and wrapper from this kit (`tools/gh_exp_run.sh`).
Raw runs: `results/fullstack/m23gh/<inst>/<label>/runN`.

What the flag does (see the branch): `bump_map` (oomwoo_clean) records every bumper contact; contacts within 0.10 m of an
obstacle or unknown space on the static map are brushes and ignored (M21 data: about 80 % of contact estimates in
living_room are that close to a mapped cell); the rest go into the Nav2 global costmap (marking-only ObstacleLayer on
`/bump_map/points`) and into the coverage planner, which skips waypoints within 0.20 m of one and hands a reactive leg
that would approach one to Nav2.

World `test_room_low` = test_room + four boxes 0.3 x 0.3 x 0.05 m on the open floor: under the LiDAR (beams at 8.8 cm),
inside the bumper (1.25-7.9 cm); the stock test_room map has no trace of them.

## Results

`python3 bench/fullstack/m20_lattice_ab.py m23gh tactile,off` (medians per run; esc = held-bumper peel-offs + wedge
escapes, skip = waypoints given up; no run passes the 0.80 efficiency gate in these worlds):

| world, executor | arm | runs | reached 90 % | coverage | eff@90 | contact s | esc | skip | t90 s |
|---|---|---|---|---|---|---|---|---|---|
| test_room_low, reactive | tactile | 8 | 7 | 0.835-0.966 | 0.754 | 19.9 | 12 | 10 | 553 |
| test_room_low, reactive | off | 8 | 5 | 0.686-0.955 | 0.693 | 195.6 | 25 | 46 | 803 |
| test_room_low, nav2 | tactile | 6 | 6 | 0.938-0.956 | 0.753 | 20.1 | 12 | 12 | 786 |
| test_room_low, nav2 | off | 6 | 2 | 0.824-0.916 | 0.671 | 221.6 | 25 | 50 | 1017 |
| living_room, reactive | tactile | 6 | 5 | 0.894-0.912 | 0.487 | 13.5 | 8 | 6 | 431 |
| living_room, reactive | off | 6 | 4 | 0.889-0.915 | 0.495 | 24.4 | 14 | 10 | 421 |

- Off, the robot spends about 190 s per run against the four boxes (`contact_map.py m23gh tl_reactive tactile,off`),
  87 % of it at a spot it had already touched more than 5 s earlier (`repeat_contacts.py`), and uses up the escape budget
  (25) in every run. With the layer: about 16 s per run on the boxes (the first touches), escapes halve.
- test_room_low reactive, tactile: 7 runs reach 90 % at 542-582 s; run 3 wedged north of the sofa (gap to the wall
  about 0.345 m, robot 0.35 m) and ended on plateau at 0.835. Those contacts are within 0.10 m of the map, so the layer
  does not act there: the same trap as without it (off run 7 ended on plateau at 0.686).
- living_room: the layer is meant to stay out of the way (brushes against mapped furniture are ignored); contact time
  drops from 24.4 to 13.5 s per run, coverage and efficiency are unchanged.

## M24: the contact map kept across cleanings (GitHub Actions run 46990120993)

Same branch on both arms, test_room_low, reactive executor, `tactile:=true`. A job runs 5 cleanings one after the other
in one container (`tools/gh_exp_seq.sh`); 4 jobs per arm. Arm "kept" adds `tactile_map:=/out/tactile.json`, so bump_map
starts cleaning k with the contacts of cleanings 1..k-1; arm "fresh" starts every cleaning with an empty map.
`python3 bench/fullstack/seq_learning.py m24gh tl_reactive` (means over the 4 sequences):

| cleaning | kept: reached 90 % | t90 s | contact s, all | on the boxes | contacts in the file | fresh: reached 90 % | t90 s | contact s, all | on the boxes |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 4/4 | 566 | 22.4 | 19.0 | 45 | 3/4 | 587 | 43.3 | 19.5 |
| 2 | 4/4 | 536 | 7.2 | 5.6 | 61 | 2/4 | 567 | 64.4 | 17.7 |
| 3 | 4/4 | 524 | 2.4 | 1.0 | 67 | 3/4 | 560 | 29.0 | 16.7 |
| 4 | 4/4 | 516 | 0.9 | 0.1 | 69 | 3/4 | 578 | 30.8 | 18.3 |
| 5 | 4/4 | 519 | 1.0 | 0.6 | 71 | 4/4 | 562 | 22.8 | 18.2 |

- Kept: the time against the boxes drops from 19 s in the first cleaning to under 1 s from the fourth on, and all 20
  cleanings reach 90 % (fresh: 15/20, the boxes cost about 18 s in every cleaning). Time to 90 % drops by about 50 s.
- The file keeps growing slowly (45 to 71 contact cells): later cleanings still add a few touches at new spots around
  the same boxes. Nothing is ever forgotten, so a moved chair would stay in the map; a decay rule is not in this branch.
