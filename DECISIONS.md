# Decisions Log

Confirmed decisions and their rationale. Where an entry here differs from the
specification v1.0 PDF, **this log takes precedence**.

---

## D-001 — Keep ROS 2 Humble; run it in Docker on the Raspberry Pi 5

- **Date:** 2026-10-28
- **Status:** Confirmed by user
- **Context:** The specification selects Ubuntu 22.04 + ROS 2 Humble on both the PC and
  the Pi 5. Ubuntu 22.04 does not officially support the Raspberry Pi 5 (Pi 5 support
  began with Ubuntu 23.10; 24.04 is the first supporting LTS), and Humble targets 22.04.
- **Decision:** Keep ROS 2 Humble.
  - Development PC: Ubuntu 22.04 + Humble in VMware (unchanged).
  - Raspberry Pi 5: a supported host OS (to be chosen at Pi setup) with Humble in a Docker container.
- **Alternative rejected:** Ubuntu 24.04 + ROS 2 Jazzy on both machines (recommended by the
  assistant for simplicity and longer support; user chose to keep Humble).
- **Consequences:**
  - Humble support ends May 2027.
  - TurtleBot3 simulation on Humble uses Gazebo Classic, which is end-of-life (works, no further fixes).
  - Pi setup must handle Docker USB device passthrough (LiDAR, webcam, Arduino, servo adapter),
    networking with the PC, and container rebuilds.

## D-002 — Pi 5 power bank accepted (5 V / 5 A, 5000 mAh), subject to checks

- **Date:** 2026-10-28
- **Status:** Confirmed; verification pending
- **Decision:** Use the user's 5 V / 5 A, 5000 mAh power bank for the Pi 5.
- **To verify at Pi setup:** the Pi 5 detects a 5 A supply (USB-PD negotiation) and enables
  full USB current; no undervoltage warnings under load.
- **To verify at M7:** measured runtime under a full mission load. Estimated ≈1 hour or less
  (≈12–13 Wh usable vs. ≈8–12 W estimated load).

## D-003 — Arm zero position is the camera scan pose during exploration

- **Date:** 2026-10-28
- **Status:** Confirmed by user
- **Context:** The only camera is mounted on the SO-101 arm, but YOLO must detect the
  button while the robot explores.
- **Decision:** The arm's zero position is the scan pose. The arm stays powered and holds
  this pose while the base drives and explores.
- **To verify at M8:** the zero pose gives a clear forward camera view; it does not block the
  LiDAR's 360° scan plane; it stays within the robot footprint used by Nav2; arm behaviour
  from this pose when the E-stop removes servo power (drop risk).

---

## Open items

| ID | Item | Check at | Notes |
|---|---|---|---|
| O-001 | Arduino Uno R3 pins: touchscreen shield vs. L298N | M7 | Shield model unknown. Common Uno TFT shields leave ~4–5 free pins; L298N normally needs 6. Possible fixes: different wiring scheme, different motor driver, or separate board for the display. Shield model needed by M7. |
| O-002 | Pi 5 power-bank 5 A negotiation and runtime | Pi setup / M7 | See D-002. |
| O-003 | Package compatibility with Humble (RPLIDAR C1 driver, frontier exploration, SO-101 software) | M1 | Verify before installing. |

All other open engineering questions from specification section 14 remain open.
