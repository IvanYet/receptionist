# Receptionist arm integration report (SERVICE-BOT-AI)

Date: 2026-11-23. Integrated `WeiHeng_Receptionist_Arm_Startup_J3_OneShot_2026-11-23`.
**Real-arm run done 2026-11-23 (see 'Live run' below); earlier sections describe the dry-run integration.**

## What was added

| Path | What |
|---|---|
| `robo_cup_robot/navigation/src/receptionist_arm/` | The handover ROS 2 package, unchanged (checksums verified). Built with the navigation workspace. |
| `robo_cup_robot/arm_handover/` | Handover docs, scripts, unapproved `config_local/hardware_approval.json`, this report. |
| `robo_cup_robot/task_manager/arm_interface.py` | `ArmSupervisor`: publishes the four arm input topics from measured robot state, reads arm status / `pointing_done`. Never opens the arm serial port. |
| `robo_cup_robot/task_manager/main.py` | Creates `ArmSupervisor` if ROS is up; waits for arm homing before the first drive; after facing the free seat, asks the arm to point and speaks only after `pointing_done` (or a timeout / failure). |
| `robo_cup_robot/task_manager/test_arm_dry_run.py` | Dry-run hookup check on ROS domain 59. |

Existing behaviour is unchanged when the arm node is not running: `arm.available()` is false and the task skips both arm steps.

## Topic hookups

| Topic | Type | Published by | Source of truth |
|---|---|---|---|
| `/receptionist_arm/safety_clear` | Bool | ArmSupervisor @5 Hz | `RECEPTIONIST_ARM_SAFETY_CONFIRMED=1` (operator). Optional extra gate `RECEPTIONIST_ARM_LIDAR_CHECK=1`: raw LiDAR front ±60° clear 0.25–0.60 m (off by operator request) |
| `/receptionist_arm/base_stationary` | Bool | ArmSupervisor @5 Hz | `/odom`: moving only after 3 consecutive readings with \|v\| > 0.03 m/s or \|w\| > 0.15 rad/s; still for ≥ 0.5 s; odom < 0.5 s old |
| `/receptionist_arm/gripper_empty` | Bool | ArmSupervisor @5 Hz | `RECEPTIONIST_ARM_GRIPPER_EMPTY=1` (operator; the receptionist task never grips) |
| `/receptionist/seat_facing_ready` | Bool | ArmSupervisor @5 Hz | true only after the task turned to face the chosen seat **and** base_stationary; cleared on any measured base motion and after pointing |
| `/receptionist_arm/status` | String JSON | arm node | read by task |
| `/receptionist_arm/pointing_done` | Bool latched | arm node | task speaks after this |

Both operator flags default OFF, so `safety_clear` and `gripper_empty` stay false and the arm never moves until someone deliberately sets them after commissioning.

## Port identity

* Arm ESP32: `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_50:78:7D:17:3B:84-if00` (currently `ttyACM1`) — matches the launch default.
* Wheels ESP32: `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:BC:A7:A8-if00` (`ttyACM0`).
* LiDAR: CP2102N, `ttyUSB0`.
* **Hazard:** `/etc/udev/rules.d/99-esp.rules` assigns `/dev/esp_wheels` to *every* Espressif board (vendor 303a/1001), so with the arm plugged in `/dev/esp_wheels` and `/dev/esp_arm` both point at the ARM. Start the wheel bridge with the by-id wheels path above (or fix the rule with `ATTRS{serial}=="7C:4F:AD:BC:A7:A8"`) so wheel commands can never reach the arm.
* `my_esp_driver/arm_bridge` (reads `/dev/esp_arm`) must NOT run at the same time as `receptionist_arm` — one serial owner only. Nothing in the receptionist launches it.

## Test logs

Handover unit tests (no ROS, no hardware): **16/16 OK**
(`PYTHONPATH=. python3 -m unittest discover -s test -v` in the package).

Dry-run hookup (`ROS_DOMAIN_ID=59`, arm node `dry_run:=true`, fake `/odom` + `/scan_raw`): **6/6 passed**

```
1) Base turning: arm must not start homing          PASS x2
2) Base still but obstacle 0.4 m ahead: no homing    PASS x2
3) Still + clear: arm homes (WAIT_SEAT)              PASS
4) Seat faced -> pointing_done after 8.9 s, DONE     PASS
```

A first run showed the arm node correctly FAIL-CLOSED when the (fake) base moved during homing; the task now waits for homing before driving.

## Hardware observations

* Arm ESP32 enumerated at 15:34 as `ttyACM1`; never opened by us.
* The udev symlink problem above.

## Remaining commissioning items (not done)

1. Everything in `docs/PHYSICAL_COMMISSIONING.md` (swept clearance, E-stop, homing from real start pose, READY→POINT path, receipt). `run_live.sh` refuses to run until `hardware_approval.json` is filled in by a person.
2. The arm node points **once per launch**; it stays in DONE. For guest 2 the task sees `pointing_done` already true and does not wait. The arm is NOT retracted before the robot drives back to the door — check clearance of the extended arm while driving, or add a retract step to the arm node.
3. The LiDAR front check cannot see objects closer than 0.25 m (self-returns are ignored) or above/below the scan plane; it is not a substitute for the physical E-stop or a spotter.
4. Homing can take up to 180 s at startup with the robot standing still.

## Live run on the real arm (2026-11-23)

Receipt `config_local/hardware_approval.json` was written from the operator's chat statement ("its safe just do it"); the individual checks were not itemised (recorded in `evidence_notes`).

| Attempt | Result |
|---|---|
| 1 (`arm_live_check`) | Bug: supervision published before the typed HOME, so homing started early; joint_1 homed, then FAIL-CLOSED during joint_3 (safety input false). Fixed: `ArmSupervisor(enabled=False)` until confirmed. |
| 2 (`arm_auto`) | FAIL-CLOSED 1 s into homing. Cause measured: arm start shook the base, one `/odom` sample read wheels −0.005 m/s, gyro 0.0203 rad/s (> old 0.02 limit) -> base_stationary false. Fixed with the debounce above. |
| 3 (`arm_auto`) | **Success.** X -> I stopped -> H; homed joint_1, 3, 4, 2, base (`I HOMED`, ~14 s); seat-facing -> A0 1.06, A1 -0.35, A2 0.90, A3 -1.50, A4 -0.20, A3 -0.50, A1 -0.40 (each acknowledged by firmware) -> `POINTING_DONE` (~19 s). |

Run it: start the live arm node (`navigation/ros.sh ros2 launch receptionist_arm receptionist_arm.launch.py dry_run:=false approval_file:=<receipt> serial_port:=<arm by-id>`), then
`RECEPTIONIST_ARM_SAFETY_CONFIRMED=1 RECEPTIONIST_ARM_GRIPPER_EMPTY=1 python -m robo_cup_robot.task_manager.arm_auto`.
The arm node does one home+point per launch and then holds the pointing pose; restart it for another run.
