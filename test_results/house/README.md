# House Test Results — M5.8 (dynamic obstacles)

World `worlds/turtlebot3_house_closed.world`: `turtlebot3_house` with its only opening to the
outdoor courtyard closed (the user asked to test in the house again; D-014). Every run: Part 1
`odom:=none` (C1 LiDAR 12 m + `scan_body_filter` 0.25 m), Part 3 Hector `odom:=hector`, Part 4
Nav2, RViz and the Gazebo window, fresh start. Pose error: `scripts/slam_compare_monitor.py`;
tilt: simulation IMU used as a measuring tool only (the robot has no IMU). Chairs:
`models/test_chair` (four 3 cm legs; the LiDAR sees only the legs).

## 1. Exploration of the house (2026-11-17, Nav2 settings of M5.7)

Part 5 from (-1.5, 1.0): 45 frontier goals, about 44 m, map complete and clean
(`explore_house_map.png`), Hector error 2–4 cm, max tilt 0.39°. Then, on the way back through
the door of the lower-left room at (-6.24, 0.06), **Hector's pose jumped 138 m in one scan**
(`explore_house_pose_errors.csv`): no reset message, no tilt. Not explained; a localization
guard that stops the robot is still to be built.

## 2. One new chair on the way back (`chair_return*`)

Start (-3.5, 0.5) → B (6.0, 0.8); a chair then spawned at (-1.0, 0.4); back to the start:
both legs succeeded (39.7 s, 44.1 s); 6 plans through the chair, then round it (5.9 s); closest
0.61 m (centres). The chair was seen through the door and the straight corridor from 7 m, so
it was not a surprise at close range. Chair visible in Hector's map as four leg cells.

## 3. Chairs between rooms (`scripts/scenarios/house_chairs.yaml`, 6 legs, 3 chairs)

Chair 3 at (-0.8, 0.6) leaves only about 0.48 m beside it at the corridor exit — kept on
purpose as the "practically blocked" case (the user: the real robot will meet such places).

| Run | Nav2 settings | Legs | Max tilt | Hector max error | Map check (removed / present chairs) | What happened |
|---|---|---|---|---|---|---|
| 1 | NavFn, 20 m rolling window | 3 of 4 done, stopped | **23° / 9°** | 11 m | – | NavFn planned through the 0.48 m gap (it keeps the robot centre only 0.07 m from obstacles); controller refused, recoveries, same plan again for 80 s; robot climbed a chair leg it could not see (inside the 0.25 m filtered zone) and lost its pose |
| 2 | Smac Lattice | 4/6 | 0.40° | 0.30 m | 1/4 | leg 1 failed: goal 10.5 m away, outside the 20 m window (planner searched to its 5 s limit); tight chair passed safely |
| 3 | Lattice + global costmap = whole Hector map | 3/6 | **27° / 35°** | 3.5 m | 1/4 | far goal now fine; climbed at the tight chair again |
| 4 | + footprint_padding 0.05 | 3/6 (stopped) | 1.2° | 2.6 m | – | no climb; Hector lost while spinning at 1.0 rad/s in the corridor mouth |
| 5 | + turning 0.5 rad/s, 3 recovery rounds (`chairs_tuned*`) | 4/6 | 0.40° | 6.3 cm | 2/4 | tight chair failed safely (55 s); leg 6 failed: removed chair 3 still in Hector's map |
| 6 | + Hector log-odds clamp ±3.5, map update 0.2 m (`chairs_clamp*`) | 3/6 | 0.39° | 5.5 cm | 1/4 (chair 1 cleared) | after the tight chair the robot stood wedged: "Starting point in lethal space" |

Planner timing (`scripts/plan_timing.py`, robot at (-4, 4)): NavFn and Lattice both 0.00–0.02 s
for goals 3–8 m away; the 10.5 m goal failed for both (NavFn at once, Lattice after 5 s) —
outside the 20 m rolling window; without planning through unknown space even the corridor
failed.

## 4. Chairs in one room (`scripts/scenarios/house_room_chairs.yaml`, `room_chairs*`)

The user's scenario: the robot wanders twice round the table of the large room
(D (-4, 4) → A (-4.3, 0.7) → B (-0.9, 1.3) → C (-0.9, 4.4) → D); chairs appear, move and go
between the legs (up to three at once, each with at least ~0.5 m beside it). Final settings of
run 6.

| Leg | Chairs | Result | Closest to a chair |
|---|---|---|---|
| 1 D→A | none | ✅ 18.9 s | – |
| 2 A→B | chair 1 new (-2.6, 1.0) | ✅ 40.6 s | 0.61 m |
| 3 B→C | chair 2 new (-0.9, 2.9) | ✅ 20.0 s | 0.58 m |
| 4 C→D | chair 3 new (-2.5, 4.2) | ✅ 41.4 s | 0.59 m |
| 5 D→A | chair 1 moved to (-4.1, 2.3) | ✅ 22.1 s | 0.53 m |
| 6 A→B | (old place of chair 1 free) | ✅ 16.3 s (leg 2 with the chair: 40.6 s) | – |
| 7 B→C | chair 2 removed | ✅ 16.5 s (leg 3 with the chair: 20.0 s) | – |
| 8 C→D | chair 3 moved to (-1.8, 4.5) | ✅ 26.4 s | 0.62 m |

**8/8 legs; map 5/5 correct** — the three removed chairs are gone from Hector's map, the two
present ones are in it (`room_chairs_map.png`); max tilt 0.40° (no contact); Hector error at
most 5.6 cm over 33 m.

## Open

- A gap narrower than the robot plus margin (chair 3 between rooms): the robot still gets
  wedged near it; footprint_padding 0.10 (virtual width 0.51 m > 0.48 m gap) is proposed.
- Blocked-way detection takes 55–89 s (criterion: quickly).
- Localization guard (stop on impossible pose jumps) not built yet.
- Big building with the M5.8 settings: 10/10 legs, map 100 %, but max error 10.8 cm (was
  7.3 cm) — `test_results/big_building/tour4_m58_settings_pose_errors.csv`.
