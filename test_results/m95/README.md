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

(Results of try 4 and phase 2 follow.)
