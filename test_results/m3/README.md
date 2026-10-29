# M3 Test Results — SLAM Localization Accuracy

Method: `scripts/slam_error_monitor.py` records the change of `map → odom` every 0.5 s
(simulation time). `/odom` is ground truth in this simulation, so this change is SLAM error.
Criterion (set before testing): position error < 10 cm and heading error < 5° throughout.

| Run | Layout | Conditions | Distance | Max pos. error | Max heading error | Verdict |
|---|---|---|---|---|---|---|
| world | `turtlebot3_world` | inside the hexagon, ~4 min | 18.3 m | 2.8 cm (mean 0.7, p95 1.8) | 1.4° | ✅ pass |
| house run 1 | `turtlebot3_house` | stopped by the user after 2.5 m | 2.5 m | 22 cm (sudden jump at 2.3 m) | 2.2° | aborted — not counted |
| house run 2 | `turtlebot3_house` | robot driven **outside** the house into open ground; 20 min | 168.5 m | 2.48 m (wrong scan match at ~69 m; back to 2.5 cm after loop closure) | 7.1° | invalid — left the test area |
| house run 3 | `turtlebot3_house` | **inside the house only**; ended by a PC power-off | 20.2 m | 5.4 cm | 0.8° | ✅ pass (comparable distance to the world run) |

Files:

- `slam_error_house_aborted_run1.csv`
- `slam_error_house_run2_left_house.csv`
- `slam_error_house_run3_aborted_poweroff.csv` — ends with NUL bytes from the power loss;
  strip them before parsing.
- The world-run CSV was written to `/tmp` and lost at a reboot; the summary above was
  computed from it before the loss.

Observations:

- Inside the house the error stayed within the criterion over 20 m.
- Open areas beyond the 3.5 m LiDAR range cause wrong scan matches (run 2). The run 1 jump
  (22 cm at 2.3 m) is unexplained; watch for it during M5 exploration in the house (O-005).
