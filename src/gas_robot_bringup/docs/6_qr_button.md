# Part 6 — Go to the Gas-Shutoff Button (QR code)

**Files:** `launch/6_qr_button.launch.py`, `config/qr_button.yaml`, `nodes/qr_detector.py`,
`nodes/button_approach.py`, `worlds/house_qr.world`, `rviz/button.rviz`
**Milestone:** M5.9 N (decision D-016)
**Purpose:** the robot is told where the gas-shutoff button is. It drives there with Nav2
(avoiding obstacles), finds the button with its camera, and positions itself square in front of
it, ready for the arm (later milestones).

In this phase the button is shown by a **QR code** with the text `gas emergency button`.
Other QR codes (`fire extinguisher`, `electrical panel`, …) are decoys: the robot reads every
code and only goes to the one with the target text.

## The camera

On the real robot the webcam sits on the SO-101 gripper. While the robot drives, the arm is in
its zero pose and the camera looks straight ahead, parallel to the floor. The simulation has no
arm movement, so the camera is fixed "in the air" where the zero pose would hold it:
x 0.28 m (forward), y 0, z 0.39 m (height), estimated from the CAD file.

| Item | Value |
|---|---|
| Image | `/camera/image_raw`, 640 × 480, about 8 Hz in the VM |
| Calibration | `/camera/camera_info` (focal length 502 px) |
| Frame | `camera_optical_frame` (z forward, x right, y down) |
| Field of view | 65° horizontal (assumed webcam) |

In Gazebo the arm links are not drawn (they would stand in the camera's view); RViz still shows
the full robot.

## Run

Development PC, six terminals, in this order. In each:
`cd ~/gas_response_robot && source install/setup.bash`

| Terminal | Command | Wait for |
|---|---|---|
| 1 | `ros2 launch gas_robot_bringup 1_simulation.launch.py robot:=gas_robot odom:=none world:=house_qr x_pose:=-4.0 y_pose:=4.0` | `Successfully spawned entity [gas_robot]` |
| 2 | `ros2 launch gas_robot_bringup 3_slam_hector.launch.py odom:=hector` | Hector running |
| 3 | `ros2 launch gas_robot_bringup 4_navigation.launch.py robot:=gas_robot` | `Managed nodes are active` |
| 4 | `ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=button` | RViz with the camera image |
| 5 | `ros2 launch gas_robot_bringup 6_qr_button.launch.py target_x:=-0.125 target_y:=3.0` | robot starts moving |
| 6 (optional) | `ros2 topic echo /button_approach/status` | the result |

`house_qr` has four plates in the large room: the target on the east wall at (-0.125, 3.0) and
three decoys, one only 0.55 m beside it.

## What happens

| State (`/button_approach/status`) | What the robot does |
|---|---|
| `WAITING` | waits for Hector's pose, the camera mounting, the LiDAR and Nav2 |
| `APPROACH` | Nav2 (LiDAR: obstacle avoidance, replanning) drives to a pose 1.0 m in front of the given position (closer, down to 0.45 m, where there is no room). Which side of the wall is "in front" comes from the SLAM map. Positions further than 8 m are reached waypoint by waypoint along an A* path on the SLAM map (Nav2 aborted a 22 m goal in the big building 4 times; the cause was not checked). **The camera works at the same time:** as soon as it reads the target code, its measured position replaces the given one and Nav2 gets the corrected goal. A goal is kept while it stays valid (no jumping between candidates) |
| `SEARCH` | only if the code is not in view: turns left and right, then a full turn; then moves along the wall (±0.7 m, ±1.4 m, with Nav2) and looks again |
| `ALIGN` | measure (camera: code position; LiDAR: wall direction), then slow direct moves: first a pose 0.25 m further out, then the final pose. Big corrections (> 0.30 m or > 35°), or a direct move that is blocked / has no room to turn, go through Nav2 instead (it replans around the obstacle) |
| `SUCCEEDED` | square to the wall, code on the robot's centre line, camera 0.30 m from the code (within 2 cm, 2 cm, 2°) |
| `TARGET_NOT_FOUND` | the target code was not seen near the given position (decoys are never accepted) |
| `FAILED` | with the reason: approach pose not reachable, no room to turn, something too close, code lost, not within the tolerances |

Why the last centimetres are not driven by Nav2: Nav2 keeps the robot 0.50 m away from walls
(inflation) and, with a goal tolerance of a few centimetres, its controller hunted round the goal
(tested: 45 s for 0.33 m, with recoveries). The direct moves are slow (0.10 m/s, 0.35 rad/s),
stop if the LiDAR sees anything within 5 cm of the robot's outline, and turn only where the
swept outline stays clear; when they cannot continue, Nav2 takes over to find another way.

Where the measurements come from:

- **Code position and identity:** camera (`qr_detector`): the four corners of the code and its
  known size (0.15 m) give its 3D position, about 1 cm accurate up to 1.25 m.
- **Wall direction:** LiDAR, a straight line fitted to the wall around the code. The code alone
  gives its facing direction only to 5–10° when seen head-on.

## RViz (`layout:=button`)

| Display | Shows |
|---|---|
| Camera (QR codes outlined) | `/qr/image_annotated`: green = target, red = decoy, with the distance |
| QR codes seen | `/qr/markers`: each code read, at its measured place |
| Button approach | `/button_approach/markers`: orange ball = given position, blue arrow = Nav2 approach goal, green arrow = next alignment pose |

## Options

| Argument | Default | Meaning |
|---|---|---|
| `target_x:=` `target_y:=` | — (required) | position of the code on the wall [m] |
| `coordinates:=` | `world` | `world`: Gazebo coordinates, converted with `start_x`/`start_y` (Hector's map starts at the robot's start pose, heading 0). `map`: map coordinates (real robot) |
| `start_x:=` `start_y:=` | `-4.0` `4.0` | robot start in the world (same as Part 1 `x_pose`/`y_pose`) |
| `target_yaw:=` | empty | direction the code faces [rad], if known; empty = from the map |
| `params_file:=` | `config/qr_button.yaml` | parameters of both nodes |

## What can be edited (`config/qr_button.yaml`)

| Parameter | Value | Meaning |
|---|---|---|
| `target_text` | `gas emergency button` | text of the goal code |
| `qr_size` | 0.15 | printed code size [m] (without the white border) |
| `decoder` | `wechat` | `wechat` read up to 2 m, `opencv` about 1 m |
| `approach_distance` | 1.0 | Nav2 goal distance in front of the code [m] |
| `final_distance` | 0.30 | camera-to-code distance at the end [m] (to agree with the arm reach) |
| `tolerance_lateral` / `_distance` / `_yaw_deg` | 0.02 / 0.02 / 2.0 | when the alignment is done |
| `safety_margin` | 0.05 | stop if anything is this close to the outline [m] |
| `turn_speed` / `drive_speed` | 0.35 / 0.10 | alignment speeds |
| `align_nav2_above_lateral` / `_yaw_deg` | 0.30 / 35 | bigger corrections go through Nav2 |
| `far_goal_distance` | 8.0 | beyond this: waypoints along an A* path on the SLAM map |
| `wall_search_offsets` | ±0.7, ±1.4 | where to look again along the wall |
| `max_rate` (qr_detector) | 4.0 | images read per second (CPU) |

## Needed once on a new PC

The QR reader needs OpenCV with its QR decoder, which the Ubuntu package lacks (D-016):

```bash
python3 -m pip install --no-deps --target ~/.venvs/qr/lib opencv-contrib-python-headless==4.7.0.72
```

To change or add plates (only needed to make new codes):

```bash
python3 -m pip install --target ~/.venvs/qr/lib qrcode==7.4.2
PYTHONPATH=~/.venvs/qr/lib python3 scripts/qr/make_qr_models.py
colcon build --symlink-install
```

## Tests

- Camera reading and measuring accuracy (robot standing still):
  `python3 scripts/qr_detection_test.py test_results/qr_button/detection.csv`
- Whole mission, one scenario per fresh start (`scripts/scenarios/qr_*.yaml`):
  `python3 scripts/qr_button_test.py scripts/scenarios/qr_room_decoys.yaml test_results/qr_button/missions.csv`

- Hard tests (`scripts/scenarios/qr_hard_*.yaml`, results in `hard.csv`): crowded wall with
  near-miss texts, corner, narrow corridor, chair in front of the code, position 1.3 m wrong,
  a chair appearing during the alignment, the big building (about 28 m):
  `python3 scripts/qr_button_test.py scripts/scenarios/qr_hard_crowded.yaml test_results/qr_button/hard.csv`

Results: `test_results/qr_button/README.md`.
