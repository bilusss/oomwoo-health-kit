# M33 (2027-01-02): the clear way

Branch of the fork: `nav2-soft-clearance` 15c893e, on jazzy 71a81fd. Three numbers in `nav2_params.yaml`, and a few lines so that keep-out zones
work as before.

## How it came up

The dock cycle (`docs/m31`) lost its robots in narrow places: two of the three trips of dock3 that failed ended wedged between chair legs, with free
floor right beside them. Nav2 had planned through there. `bench/dock/home_paths.py` plans the ways to the dock as NavFn does, from 400 places in each of
the ten flats. On 68 % of them the robot would touch something.

In `nav2_params.yaml` the inflation radius (0.10 m) is smaller than the robot's (0.1745 m). That is on purpose: 0.175 m would close the gaps of about 0.4 m
under furniture. But a cell is then either blocked or free, and a place where the robot does not fit costs as much as open floor.

## The setting

In Nav2's inflation layer two things decide: up to the inscribed radius (from `robot_radius`) a cell is blocked, from there to `inflation_radius` it has a
price. With `robot_radius: 0.10` in the global costmap the same cells are blocked as today, and the price comes on top. Ways to the dock on paper
(`results/dock/home_paths.txt`, 4000 starts):

| `robot_radius`, `inflation_radius`, `cost_scaling_factor` | would touch something | less than 5 cm to spare | no way | mean length |
|---|---|---|---|---|
| 0.1745, 0.10, 10 (now) | 68.3 % | 75.3 % | 0 | 5.11 m |
| 0.10, 0.25, 3 (the branch) | 1.0 % | 13.4 % | 0 | 5.36 m |
| 0.10, 0.25, 1 to 10 | 0.5 to 1.1 % | 13 to 14 % | 0 | 5.34 to 5.38 m |
| 0.10, 0.35, 3 to 10 | 0.8 to 1.1 % | 14 % | 0 | 5.44 to 5.48 m |
| 0.10, 0.50, 3 | 2.9 % | 15 % | 0 | 5.79 m |
| 0.10, 0.20, 3 to 20 | 1.1 to 1.5 % | 73 % | 0 | 5.23 to 5.25 m |
| 0.10, 0.15, any | 67 % | 75 % | 0 | 5.15 m |
| 0.1745, 0.1745, 10 | 0 | 74 % | 0.1 % | 5.21 m |

- It is not a matter of the exact numbers: everything from 0.20 to 0.35 m keeps the robot off the furniture.
- The last row is the textbook setting. Only 0.1 % of the starts have no way, but a robot whose pose is 5 cm off stands in a blocked cell then.

![Ways to the dock in flat 4a785828](ways.png)

`uv run --no-project --with numpy --with scipy --with pillow python bench/dock/draw_ways.py 4a785828 docs/m33/ways.png`

Keep-out zones: a costmap has one hard limit for furniture and for zones. With 0.10 m a plan could lead the body up to 7 cm into a zone. So with a
`keepout_mask` the overlay sets the global costmap back to the body's radius.

## Trips home from 22 hard places

Places where earlier trips were slow or failed (`bench/dock/home.places`), one trip from each, `tools/home_from.sh`, `bench/dock/home_table.py`. Local, one run:

HOME1

"backs out": `dock_cycle` drives 20 cm back when the robot has not moved for 12 s on the way home.

## Coverage

SOFT

## Dock cycles

CYCLES

## Looked at and left alone: gap filling

After the sweep the planner aims at uncovered cells (`_gapfill_waypoints`), but on the way it drops every target whose surroundings are more than 60 %
clean (`_covered_at`). So narrow strips are on the list in all three passes and nobody goes there. Offline (`bench/planner/gapfill.py`, 3 cm tracking
noise, ten flats, no collisions):

| rule for a target | coverage | gap filling | all |
|---|---|---|---|
| now | 0.968 | 14 m | 267 m |
| skip it only when its own cell is clean | 0.971 | 21 m | 274 m |
| a target has to clean 12 cells (0.03 m2) or more | 0.974 | 22 m | 275 m |
| 6 cells or more | 0.980 | 43 m | 295 m |

One point for 11 % more driving is not worth a change now. In the simulation the runs end at 0.93, so most of what is missing there has other reasons.
