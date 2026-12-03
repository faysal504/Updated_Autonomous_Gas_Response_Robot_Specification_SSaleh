# Test Results — M5.9 N: arm camera; drive to the button shown by a QR code

Decision D-016. Date: 2026-12-04. All runs in the simulation on the development PC (VMware),
Gazebo window and RViz (`layout:=button`) open.

Every mission run: fresh start of Part 1 `robot:=gas_robot odom:=none` (house, start
(-4.0, 4.0), heading 0), Part 3 Hector `odom:=hector`, Part 4 Nav2 `robot:=gas_robot`; then
`scripts/qr_button_test.py <scenario> missions.csv` spawns the scenario's plates and chairs,
starts Part 6 with the scenario's given position and measures the **true** result from Gazebo
(`/odom_ground_truth` and the plate's spawn pose). The robot itself knows nothing from Gazebo:
it uses only Hector's map and pose, the LiDAR and the camera.

## 1. Reading and measuring the code (robot standing still) — `detection.csv`

`scripts/qr_detection_test.py`: one plate (code 0.15 m, centre 0.40 m high) placed in front of
the camera at 30 places, 3 s of images each (about 20 images). Error = measured code centre vs
true centre (3D). Final reader (WeChat, codes taken one at a time).

| Camera to code | Facing the camera | Turned ±30° | Turned 50° | Turned 65° |
|---|---|---|---|---|
| 0.3 m | 100 %, 0.3 cm | | | |
| 0.5 m | 100 %, 0.4 cm | 100 %, 0.3–0.4 cm | 26 %, 0.5 cm | 0 % |
| 0.75 m | 100 %, 0.5 cm | | | |
| 1.0 m | 100 %, 0.5 cm | 100 %, 0.4–0.5 cm | 0 % | 0 % |
| 1.25 m | 100 %, 0.6 cm | | | |
| 1.5 m | 100 %, 2.6 cm | 94–100 %, 1.1–1.5 cm | 0 % | 0 % |
| 1.75 m | 100 %, 2.8 cm | | | |
| 2.0 m | 100 %, 1.6 cm | | | |
| 2.5 m | 0 % | | | |
| 3.0 m | 68 %, 2.4 cm (max 11.6 cm) | | | |

(read rate, mean position error.) At the side of the image (0.45 m / 0.7 m sideways): 100 %,
≤ 1.0 cm. **Facing direction of the code:** 5–11° error when the code faces the camera (once
17°, once 27°), 1–2° when it is turned 30° — the known weakness of a flat square seen head-on;
that is why the alignment takes the wall direction from the LiDAR.

**Target with a decoy 0.5 m beside it** (places 27–30, 0.75–2.0 m): both codes read in every
image; the target was measured at the decoy's place **0 times**.

Reader comparison (first run of this test, same images): Ubuntu's OpenCV 4.5.4 cannot decode
QR codes at all; OpenCV's `QRCodeDetector` (pip 4.7) read up to about 1.0 m only; the WeChat
reader up to 2.0 m.

## 2. Missions — `missions.csv`

Scenarios `scripts/scenarios/qr_*.yaml`; status messages of each run in `missions_*.jsonl`,
Part 6 output in `missions_*_part6.log`, the last camera image in `missions_*_camera.jpg`.
Pass = expected end state, robot faces the target plate, camera-to-code 0.30 ± 0.03 m,
sideways ≤ 3 cm, heading ≤ 3°, tilt ≤ 2°.

| Scenario | Run | Result | Faced plate | Camera–code [m] | Sideways [cm] | Heading [°] | Time [s] | Driven [m] | Tilt [°] | Hector error [cm] | Align steps |
|---|---|---|---|---|---|---|---|---|---|---|---|
| room_decoys (target + 3 decoys, one 0.55 m beside) | 1 | ✅ SUCCEEDED | target | 0.300 | −0.3 | 0.57 | 35.3 | 3.5 | 0.33 | 0.5 | 3 |
| room_decoys | 2 | ✅ SUCCEEDED | target | 0.298 | 0.0 | −0.02 | 34.9 | 3.5 | 0.34 | 4.1 | 3 |
| demo (`world:=house_qr`, plates in the world file) | 1 | ✅ SUCCEEDED | target | 0.301 | −0.3 | −0.40 | 37.7 | 3.5 | 0.33 | 0.5 | 3 |
| room_obstacles (+ 2 chairs on the way) | 1 | ✅ SUCCEEDED | target | 0.315 | −0.1 | −0.40 | 51.4 | 4.5 | 0.35 | 1.0 | 3 |
| room_obstacles | 2 | ✅ SUCCEEDED | target | 0.295 | −0.3 | −0.49 | 110.6 | 11.9 | 0.35 | 4.2 | 4 |
| inaccurate (given position 0.45 m wrong) | 1 | ✅ SUCCEEDED | target | 0.309 | −0.1 | −0.50 | 39.7 | 3.5 | 0.33 | 0.7 | 3 |
| inaccurate | 2 | ✅ SUCCEEDED | target | 0.304 | −0.2 | −0.78 | 40.1 | 3.5 | 0.33 | 4.0 | 3 |
| absent (only decoys) | 1 | ✅ TARGET_NOT_FOUND | — | — | — | — | 58.7 | 3.0 | 0.33 | 3.9 | — |
| absent | 2 | ✅ TARGET_NOT_FOUND | — | — | — | — | 55.7 | 2.8 | 0.33 | 4.0 | — |
| north_wall (code facing −y, decoy 0.6 m beside) | 1 | ⚠️ not run: Nav2 start-up hang | — | — | — | — | — | — | — | — | — |
| north_wall | 2 | ✅ SUCCEEDED | target | 0.294 | −0.2 | 0.01 | 33.8 | 2.7 | 0.34 | 3.8 | 3 |
| other_room (east room, nothing mapped at start) | 1 | ✅ SUCCEEDED | target | 0.299 | −0.4 | 0.22 | 81.4 | 12.8 | 0.35 | 8.6 | 3 |
| other_room | 2 | ✅ SUCCEEDED | target | 0.298 | −0.4 | −0.01 | 76.3 | 12.8 | 0.35 | 8.3 | 3 |

**12 of 12 missions passed** (the north_wall run 1 never started: see below). Over the 10
SUCCEEDED runs: camera-to-code 0.294–0.315 m (target 0.30), sideways ≤ 0.4 cm, heading
≤ 0.78°, no contact (tilt ≤ 0.35°). The robot never aligned on a decoy.

Notes:

- The alignment does not depend on Hector's accuracy: in other_room Hector was 8.3–8.6 cm off
  at the end, the final pose still within 0.4 cm, because the final pose is measured directly
  from the camera and the LiDAR.
- room_obstacles run 2: Nav2 chose the long way round the table (70 s, 11.9 m) instead of
  passing the chairs; the approach pose was moved 0.5 m sideways because a chair stood near the
  first choice. The alignment then corrected 66 cm sideways and 38° in 4 steps.
- room_obstacles run 1: 0.315 m (1.5 cm too far; the robot believed 0.6 cm): the LiDAR wall
  line near the chairs; still inside the 3 cm criterion.
- north_wall run 1 (row `TIMEOUT` in `missions.csv`): Nav2's lifecycle manager stayed silent,
  the mission waited 600 s. The same hang happened once more in a later start (caught by the
  start script and restarted). Nav2 start-up hang, also seen once in M5.9 — not a mission
  result. The mission node now reports what it is still waiting for every 15 s, and the test
  stops after 120 s of WAITING (`NOT_STARTED`).

## 3. Problems found and fixed during the tests — `first_try/`

The first round (`first_try/missions.csv`) found three problems:

| Problem | Seen in | Fix |
|---|---|---|
| **Wrong corners for a code** when several codes are in view: the WeChat reader returns the right texts but the same corners for all. The robot measured the decoy 0.6 m beside the target and moved towards it (north_wall: "code lost", then 58.7 cm sideways); it still ended on the target only because the decoy left the view up close | north_wall run 1, test image with 3 codes | `qr_detector`: codes taken one at a time (paint out the first code, read again: the text that disappeared belongs to those corners). Checked by detection places 27–30 (0 errors) and north_wall run 2 (6.9 cm sideways at step 1 instead of 60 cm) |
| **"No room to turn in place"** next to a chair: the check refused any turn with anything inside the 0.43 m turning circle, although the long robot's outline would not touch the chair leg | room_obstacles run 1 | `button_approach.turn_is_free`: the outline is turned in 3° steps and checked against every LiDAR point (3 cm margin); if the short way is blocked, the long way round is tried |
| **Scenario error**: the other_room code was placed behind a bookshelf (the camera saw only the shelf). The robot correctly reported TARGET_NOT_FOUND | other_room run 1 | code moved to x 3.4 (free wall between x 2.58 and 4.27) |

Also found while building it (before the mission tests):

- 1280 × 720 camera images came at only about 3 Hz in the VM → 640 × 480 (about 8 Hz).
- The arm, standing in its CAD pose, was in the camera's view → Gazebo draws the robot without
  the moving arm links.
- Ubuntu's OpenCV cannot decode QR codes → pip OpenCV 4.7 (4.8 needs a newer NumPy).

## For the review (values to agree on)

| Item | Value now | Why / what it affects |
|---|---|---|
| Camera position | x 0.28, y 0, z 0.39 m, level | estimated from the CAD file, zero pose ASSUMED (upper arm up, forearm and gripper forward). Please check the real zero pose of the SO-101 |
| Webcam | 640 × 480, 65° | model not identified (spec 2.4); 1280 × 720 was too slow in the VM |
| Code size / plate | 0.15 m code, 0.198 m plate | reading range 2.0 m; a smaller code is read less far |
| Code height | 0.40 m above the floor | near the camera height; must also suit the arm reach and the real button |
| Final distance | camera 0.30 m from the code (robot front about 0.21 m from the wall) | must be agreed with the arm reach for pressing (M8–M10) |
| Tolerances | 2 cm / 2 cm / 2° (robot), test criterion 3 cm / 3 cm / 3° | how precise the base must be for the arm |
| Approach distance | 1.0 m (Nav2), then alignment without Nav2 | Nav2 keeps 0.50 m from walls (inflation) |
| Given position | position of the code on the wall (x, y); in the simulation in world coordinates minus the start pose | on the real robot: relative to the start pose (map frame) |

## How to repeat

```bash
# reading test (robot standing still)
ros2 launch gas_robot_bringup 1_simulation.launch.py robot:=gas_robot odom:=none world:=turtlebot3_house_closed x_pose:=-4.0 y_pose:=4.0
ros2 run gas_robot_bringup qr_detector --ros-args -p use_sim_time:=true
python3 scripts/qr_detection_test.py test_results/qr_button/detection.csv

# one mission (fresh start of Parts 1, 3, 4 for every run)
ros2 launch gas_robot_bringup 1_simulation.launch.py robot:=gas_robot odom:=none world:=turtlebot3_house_closed x_pose:=-4.0 y_pose:=4.0
ros2 launch gas_robot_bringup 3_slam_hector.launch.py odom:=hector
ros2 launch gas_robot_bringup 4_navigation.launch.py robot:=gas_robot
ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=button
python3 scripts/qr_button_test.py scripts/scenarios/qr_room_decoys.yaml test_results/qr_button/missions.csv
# (qr_demo.yaml: Part 1 with world:=house_qr instead)
```
