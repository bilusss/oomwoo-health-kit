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
