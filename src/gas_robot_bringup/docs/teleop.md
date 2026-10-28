# Manual Driving (Keyboard Teleop)

**Command:** `ros2 run turtlebot3_teleop teleop_keyboard` (installed TurtleBot3 package)
**Purpose:** drive the simulated robot by hand to test motion, sensors and TF, and later to
build a first map at M3.

It is a separate command, not a launch file: it reads key presses and needs its own terminal.

## Run

With [Part 1](1_simulation.md) running, in another terminal (development PC):

```bash
export TURTLEBOT3_MODEL=waffle
ros2 run turtlebot3_teleop teleop_keyboard
```

Keep this terminal focused while pressing keys. Stop with `Ctrl+C`.

| Key | Action |
|---|---|
| `w` / `x` | Increase forward / backward speed by 0.01 m/s |
| `a` / `d` | Increase left / right turn rate by 0.1 rad/s |
| `s` or space | Stop |

Each press changes the speed in steps; the robot keeps moving at the current speed until you
press `s`.

## Speed limits

| Limit (Waffle) | Value |
|---|---|
| Max linear speed | 0.26 m/s |
| Max angular speed | 1.82 rad/s |
| Linear step per key | 0.01 m/s |
| Angular step per key | 0.1 rad/s |

These are constants inside the installed teleop script
(`/opt/ros/humble/lib/python3.10/site-packages/turtlebot3_teleop/script/teleop_keyboard.py`);
they are selected by `TURTLEBOT3_MODEL`. Do not edit files under `/opt`. The simulator itself
does not limit speed.

## Sending an exact velocity (no keyboard)

Useful for repeatable tests. Publishes on `/cmd_vel` (`geometry_msgs/Twist`):

```bash
# 0.1 m/s forward, turning 0.3 rad/s, 10 times per second
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1}, angular: {z: 0.3}}"

# Stop (run once after Ctrl+C on the command above)
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

`linear.x` is forward speed (m/s); `angular.z` is turn rate (rad/s, positive = left).

## How it fits the project

Later, Nav2 (M4) sends the same `/cmd_vel` messages automatically. On the real robot,
`/cmd_vel` will go to the Arduino through the base interface, with its own safety limits and
watchdog (M7).
