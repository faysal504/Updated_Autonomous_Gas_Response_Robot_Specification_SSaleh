# Test Results — M9.5: map by keyboard, then localize on the saved map and go to the button

Decision D-017. Date: 2026-12-04. World `house_qr` (house with the target code on the east
wall of the large room at (-0.125, 3.0) and three decoys). Robot `gas_robot`, Part 1
`odom:=none` (no odometry; the true pose only for measuring). **The operator is played by
Claude** at the user's request: the keyboard through the real `turtlebot3_teleop
teleop_keyboard` program (`scripts/keyboard_operator.py`), the RViz "2D Pose Estimate" click
as the same `/initialpose` message (`scripts/qr_button_test.py`).

## Phase 1 — mapping run by keyboard (Part 7)

Route `scripts/scenarios/m95_mapping_route.yaml`: 40 points through the large room (tries 1–3
also with a 6 s stop 0.6 m in front of the code — removed for try 4), the top-left room, the bottom-left room (0.9 m door),
the corridor, the east room, the middle room and the south-east room. Hector's error measured
against the true pose (`scripts/hector_error_monitor.py`).

| Try | Load (4 cores) | What happened | Files |
|---|---|---|---|
| 1 | 9–16 (Gazebo window, Firefox, all parts) | operator problems first: the keyboard program ramps the speed, the robot drove circles (fixed: slower, stop before turning, turning hysteresis); Hector's error grew to 16 cm while the robot turned left and right, then **Hector lost its pose** entering the top-left room (1.9 m, 58°) | `mapping_try1_*` |
| 2 | about 16 | **Hector lost its pose after 0.86 m**: during a slow turn in place its heading spun 180° in 3 s while the robot stood almost still | `mapping_try2_hector_error.csv` |
| 3 | 1–3 (Gazebo window off, QR reader 2 images/s, leftover processes killed, turning 0.25 rad/s) | Hector held: 2–6 cm over the first 32 m (large room, both left rooms, the 0.9 m door); then **drift** in the corridor and the east room to 22 cm (heading about 1.5°). The 15 cm guard stopped the tour once (meant for a lost pose, not drift; set to 0.5 m); a restart bug of the guard fixed. **Discarded on the user's correction:** the route stopped 6 s in front of the code (as if the operator knew where it was) | `mapping_try3_hector_error.csv` |
| 4 | 1.5–3 | LiDAR scanning route without any stop for the code; the camera only checks in passing (see below) | `mapping_try4_*` |

The user's correction (2026-12-04): the scanning is LiDAR-based (Hector builds the map from
`/scan` only); the camera only checks for QR codes during the scan; when the target is read,
the coordinate of the code's centre is recorded. This was the design already, but the route
of tries 1–3 stopped in front of the code — removed.

Try 4 (`mapping_try4_*`): the code was read **in passing** on the way to the east side of the
large room: 12 readings from ≤ 1.47 m, 90 % within 1.2 cm, map (3.904, -0.999) — 2.4 cm from
the true centre. Hector held through the large room and both left rooms (1–3 cm) and drifted
to 10–24 cm in the corridor and the east room (48 m in all). The operator script got stuck in
the east room (it has no obstacle avoidance: "blocked in front" from point 27 on), so the
middle and south-east rooms were not mapped. Not saved: the user then drove himself.

### The user's own mapping runs (keyboard window opened by Claude)

| Run | World | Result | Files |
|---|---|---|---|
| house 1 | `house_qr`, Gazebo window off | code recorded early (5 readings from ≤ 2 m); **Hector lost its pose after 4.9 m** (heading -34°, load only 1.4–2.0): most likely a fast turn — every `a`/`d` press adds 0.1 rad/s and Hector loses its pose above about 1.0 rad/s | `user_mapping_try1_hector_error.csv` |
| house 2 | `house_qr`, Gazebo window on | 44 m, error up to 24 cm; then a 0.8 m jump in the east room. The Gazebo window (VMware graphics driver, `svga_surface_destroy`) and RViz (`std::system_error`) closed by themselves; stopped by the user ("we will do that on a simple map") | `user_mapping_try2_hector_error.csv` |
| square room | `square_room_qr` (new) | code recorded (6 readings from ≤ 0.31 m, within 0.6 cm); stopped by the user for a simpler map | — |
| turtle 1 | `turtlebot3_world_qr` (new, user's choice) | code recorded **within 1 cm** (8 readings from ≤ 1.96 m, map (2.548, 3.043), true (2.550, 3.035)); then the robot drove between two pillars off the centre of the 0.8 m gap, touched a pillar and **tipped over** (roll 70°), and Hector lost its pose | `user_turtle_try1_hector_error.csv` |
| turtle 2 | `turtlebot3_world_qr` | **complete map, Hector ≤ 10 cm over 17 m** (around the outer ring); the code was read only twice (5 needed) → saved map `maps/generated/turtle1/`; the code's position taken from turtle 1 (same start pose, same map frame) | `user_turtle_try2_hector_error.csv`, `maps/generated/turtle1/` |

World `worlds/turtlebot3_world_qr.world`: the TurtleBot3 arena (hexagon, inner faces 2.54 m
from the centre, nine pillars) with the target code on the north face at (0.55, 2.54) between
two pillar columns and a decoy ("fire extinguisher") on the south face.

## Phase 2 — localization on the saved map and the mission (Parts 8, 4, 6)

`scripts/m95_make_starts.py turtle1 4 --seed 7 --origin -2.0 -0.5 --world turtlebot3_world_qr
--min-from-target 2.0 --chair-ahead 1.0`: four random start poses with ≥ 0.55 m free around
them (`scripts/scenarios/m95_turtle1_*.yaml`). Claude played the operator's RViz click (the
user's choice): `/initialpose` at the true pose plus the scenario's error; a chair appears
1.0 m in front of the robot 8 s after it starts driving. Gazebo window and RViz open.

| Start | Click error | AMCL before moving | Chair | Result (true, from Gazebo) | Time |
|---|---|---|---|---|---|
| 2: (1.88, -0.27), -105° | +0.18 m, +0.05 m, +8° | refined by 15.2 cm and -7.6° without moving; error then 13 cm / 7.5°, at the end 5.9 cm / 6.5° | avoided, closest 10.8 cm | ✅ **SUCCEEDED** in front of the target: camera–code 0.3008 m, sideways 0.3 mm, heading 0.06°; tilt 0.33° | 74.9 s, 4.3 m |

Files: `localize.csv`, `localize_m95_turtle1_2_run1.jsonl` (status messages),
`localize_m95_turtle1_2_run1_part6.log`, `localize_m95_turtle1_2_run1_camera.jpg`.

Notes:

- The alignment does not depend on AMCL being exact: AMCL was still 6 cm / 6.5° off at the
  end, the final pose was within 0.3 mm / 0.06° because it is measured from the camera and
  the LiDAR wall line.
- Nav2 waits for AMCL: until the operator clicks "2D Pose Estimate", AMCL publishes no
  `map → odom` and Nav2's global costmap cannot activate ("Timed out waiting for transform from
  base_link to map") — expected; it activates after the click.
- Starts 1, 3, 4 were generated but not run (the user asked to save the work).
