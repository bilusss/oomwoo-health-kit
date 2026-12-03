# Furnished apartments for the coverage regression

Ten real floor plans, furnished by rules, as Gazebo worlds with the map a 2D-LiDAR robot would build of them.

**Floor plans:** Swiss Dwellings v3.0.0 by Archilyse AG, licensed CC BY 4.0, https://zenodo.org/records/7788422.
Changes made here: each plan is rotated to its main wall axis; the doors between rooms are open (leaf at 90 degrees),
the entrance and balcony doors closed, a store room behind a single door shut in most plans; walls are rebuilt as
boxes from the floor outline; furniture is added. The fixed fittings (kitchen units, bathtub, shower, toilet, basin,
washing machine, built-in cupboards) are the dataset's. Generator: `bench/worldgen/sd2gz.py`, seed 1.

![suite](suite.png)

## What is modelled, and why

What matters to a robot vacuum is the height of things, so every piece is a set of boxes and cylinders with real
heights (and no meshes: gpu_lidar under llvmpipe misses them):

- LiDAR plane at 8.8 cm: the map (`<name>.pgm`) is the section at that height, written the way SLAM leaves it (faces
  it can see occupied, the inside of walls and furniture unknown).
- Under the LiDAR, over the bumper (1.25 to 7.9 cm): shower trays, bathroom scales, the discs under floor lamps,
  coat stands and pedestal tables, the arms of office-chair bases, cantilever chair tubes, shoes under 8.8 cm, toys,
  pet bowls. Free on the map, solid to the robot.
- What the robot drives under (its top is at 9.7 cm): beds on legs (16 to 24 cm), sofas and cabinets on legs
  (12 to 16 cm), wall-hung toilets, basins, vanities and TV units, kitchen units (12 cm plinth set back 6 cm), table
  and chair tops. Only the legs are on the map.
- Variants are drawn per piece (seeded): bed on legs or solid, sofa on legs, low or skirted, shower enclosure,
  walk-in or tray with a curtain, toilet wall-hung or standing, and a clutter level per flat (0 tidy to 2).
- Light things are free bodies with their real mass and a floor friction of 0.3, so the robot pushes them as a real
  one does: shoes (0.6 kg a pair), toys, bags, laundry baskets, pet bowls, the bathroom scale, bins, umbrella stands,
  bean bags; office chairs roll (10 kg, caster friction 0.03). Static, the small things acted as 6 cm kerbs the
  robot wedged on, and the five-arm chair bases held it for minutes (first GitHub runs, sd1).
- Doors are left open the way people leave them: swung until the leaf rests on the wall it hangs in (about 170
  degrees) or on whatever stops it first; square to the wall only when nothing does.

Placement rules: beds with the headboard to a wall and 55 cm free at the sides (single beds along a wall, head in a
corner), wardrobes away from windows with 70 cm in front, the sofa on the wall with the most depth ahead and the TV
unit on the facing wall, coffee table 42 cm in front of the sofa, dining tables near the kitchen or a window with room
to pull the chairs out, desks under windows, shoes and a shoe cabinet by the entrance, the dock against a living-room
or hall wall with 1 m free in front (the robot starts there). Door swings, the approach to every door and the front
of every fitting stay free, and after each piece a 50 cm walkway must still join the doors to every bed side,
wardrobe front, chair and sofa.

## A day later (`<name>_day2.world`)

The same flat after a day of living in it, to be run against the day-1 map: dining and desk chairs pulled out or
pushed in, shoes, toys, bags, baskets, lamps, bins and pet bowls moved by 10 to 50 cm, and about a third of the open
doors half shut (30 to 60 degrees). A move is kept only if it hits no wall and no other piece at robot height.
`<name>_day2.json` lists the moves; in `<name>_day2_plan.png` magenta marks what the LiDAR sees now on cells the map
calls free. On GitHub Actions: `"world": "sd:<name>:day2"`.

## Tidy (`<name>_tidy.world`, `<name>_tidy.yaml`)

The same flat with nothing loose on the floor (no shoes, toys, bags, laundry baskets, bowls, scale, umbrella stand,
bean bag), with its own map: what a robot meets on a schedule after the floor was picked up. Furniture, fittings,
doors and the start are the same. On GitHub Actions: `"world": "sd:<name>:tidy"` (the scripts take
`<name><variant>.yaml` when there is one, else the day-1 map).

## The suite

`meter m2`: what coverage_meter counts as cleanable from the map (its own rule: reachable from the start, the 15 cm
band along every obstacle left to wall-following). `robot reaches`: the share of that the robot can physically
clean (the rest is mostly behind things under the LiDAR plane). `bump-only m2`: footprint of the things under the
LiDAR plane. `axis`: share of the wall length on the two main axes (below 1: angled walls).

| world | m2 | rooms | roles | pieces | meter m2 | robot reaches | bump-only m2 | axis |
|---|---|---|---|---|---|---|---|---|
| `sd_9a72d277` | 45 | 5 | bath, living, hall, kitchen, bedroom | 15 | 25.3 | 100.0 % | 0.09 | 1.00 |
| `sd_d41feb2e` | 47 | 5 | kitchen, bedroom, living, bath, hall | 19 | 29.3 | 99.2 % | 0.46 | 1.00 |
| `sd_4622525a` | 55 | 5 | bath, kitchen, bedroom, living, hall | 15 | 35.9 | 99.5 % | 0.45 | 1.00 |
| `sd_01e6ff14` | 65 | 5 | bedroom, hall, kitchen, bath, living | 16 | 42.2 | 98.7 % | 0.86 | 0.93 |
| `sd_c75a7f14` | 70 | 6 | bedroom, bedroom2, kitchen, living, hall, bath | 20 | 39.1 | 99.3 % | 0.34 | 0.99 |
| `sd_4a785828` | 89 | 6 | kitchen, bedroom2, hall, bedroom, living, bath | 24 | 60.0 | 99.0 % | 0.66 | 1.00 |
| `sd_9f259b03` | 92 | 7 | 2x bath, living, bedroom, kitchen, bedroom2, hall | 24 | 62.3 | 99.9 % | 0.25 | 1.00 |
| `sd_43f2fe58` | 95 | 9 | kitchen, 2x bath, living, 2x hall, bedroom, 2x kids | 24 | 56.1 | 99.4 % | 1.30 | 0.82 |
| `sd_ac7ce973` | 99 | 7 | 2x bath, kitchen, bedroom, bedroom2, living, hall | 25 | 65.8 | 99.9 % | 0.21 | 1.00 |
| `sd_f9cb46b7` | 101 | 8 | 2x kids, kitchen, hall, 2x bath, bedroom, living | 29 | 66.4 | 98.9 % | 0.56 | 0.99 |

Picked by `bench/worldgen/` from 300 candidates (residential, one floor, 30 to 140 m2, sampled evenly by size): plans
where every room is furnished, the robot reaches at least 97 % of what the map promises (an earlier, looser
count) and the walls need at most
350 boxes, two or three per size band, three of them with angled walls. Each folder holds `<name>.world`,
`<name>.yaml` + `.pgm`, `spawn.args` (launch arguments for the start pose), `<name>.json` (rooms, every piece with its
variant, stats) and `<name>_plan.png` (the plan and the robot's view).

## Running

    ros2 launch oomwoo_sim_support coverage_regression.launch.py world:=$PWD/worlds/sd/sd_c75a7f14/sd_c75a7f14.world \
        map:=$PWD/worlds/sd/sd_c75a7f14/sd_c75a7f14.yaml $(cat worlds/sd/sd_c75a7f14/spawn.args)

On GitHub Actions (fork, `exp-ab`): a case with `"world": "sd:sd_c75a7f14"`; the runs get 5400 s of sim time.

To regenerate (the dataset stays outside the repo):

    uv run --no-project --with pandas --with pyarrow --with shapely python -I bench/worldgen/sd_extract.py \
        <swiss-dwellings>/geometries.csv candidates.parquet 60
    uv run --no-project --with pandas --with pyarrow --with shapely --with numpy --with scipy --with matplotlib \
        python -I bench/worldgen/sd2gz.py candidates.parquet worlds/sd 9a72d277 d41feb2e ... --day2 --tidy
