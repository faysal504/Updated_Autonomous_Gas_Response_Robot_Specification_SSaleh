# Part 7 — Mapping Run: Drive by Keyboard, Record the Button (QR code)

**Files:** `launch/7_mapping_qr.launch.py`, `nodes/qr_mapper.py`, `nodes/qr_detector.py`
**Milestone:** M9.5, phase 1 (decision D-017)
**Purpose:** the operator drives the robot by hand through the whole place. Hector builds the
map; the camera reads the QR codes; the position of the target code ("gas emergency button")
is recorded on the map. At the end the map and the code's position are saved together, for
phase 2 ([Part 8](8_localization.md)).

## Run

Development PC, five terminals. In each: `cd ~/gas_response_robot && source install/setup.bash`

| Terminal | Command | Wait for |
|---|---|---|
| 1 | `ros2 launch gas_robot_bringup 1_simulation.launch.py robot:=gas_robot odom:=none world:=house_qr x_pose:=-4.0 y_pose:=4.0 gui:=false` (Gazebo window off: lighter for the PC) | `Successfully spawned entity` |
| 2 | `ros2 launch gas_robot_bringup 3_slam_hector.launch.py odom:=hector` | map in RViz |
| 3 | `ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=button` | RViz with the camera image |
| 4 | `ros2 launch gas_robot_bringup 7_mapping_qr.launch.py name:=house1` | `recording the target code` |
| 5 | `export TURTLEBOT3_MODEL=waffle; ros2 run turtlebot3_teleop teleop_keyboard` | drive ([teleop guide](teleop.md)) |

Drive slowly through every room, along its walls (w/x speed, a/d turn, s stop): the **map is
built from the LiDAR only**. **Turn slowly** (about 0.25 rad/s, three presses of `a`): Hector
lost its pose in tests when the PC was heavily loaded. The keyboard program changes the speed
gradually: press `s` and wait until the robot stands before turning in place. You do not need
to know where the code is: **the camera only checks for QR codes in passing**, and the centre
of the target code is recorded whenever it comes into view (readings from up to 1.5 m are
preferred, up to 2 m are used otherwise). Terminal 4 prints the recorded position, e.g.
`target code at (3.906, -1.000) facing 180 deg (39 readings, 90 % within 1.2 cm)`; RViz shows
it as a green plate with an arrow.

Save (when the map is complete):

```bash
ros2 service call /qr_mapper/save std_srvs/srv/Trigger
```

Result in `maps/generated/house1/`: `map.yaml`, `map.pgm` (the map) and `qr_target.yaml` (the
code's centre `x`, `y` and facing direction `yaw` on that map, frame `map`). The map's
origin is where the robot started this run (heading 0).

## How the code's position is found

- Each reading of the target code (camera, about 1 cm accurate within 1.25 m) is put on the
  map with the robot's pose at the image time.
- Position = median of the readings within 1.5 m, or within 2 m when the code was only seen
  from further away (readings more than 0.15 m from the median are dropped).
- Facing direction = the wall line in the map around the code, pointing to the side it was
  seen from (the camera's own estimate is the fallback).

## Test (the operator played by a script)

`scripts/keyboard_operator.py` plays the person: it runs the same `teleop_keyboard` program
in a pseudo-terminal and types its keys, steering by the robot's pose on the map along the
route in `scripts/scenarios/m95_mapping_route.yaml`:

```bash
python3 scripts/keyboard_operator.py scripts/scenarios/m95_mapping_route.yaml
```

Results: `test_results/m95/README.md`.
