# Wei Heng Receptionist Arm — One-Shot Startup J3 Automatic Recovery
**Edition: 2026-11-23.** Standalone ROS 2 Humble arm controller (single independent ESP32 USB serial owner). No C21N, camera, or MoveIt runtime required.

## Normal autonomous sequence after hardware commissioning

1. Launch ROS 2 node. ESP32 connected by its own USB cable at 115200; no competing Arm serial program.
2. If first observed startup state is **J0**, automatically send `X`, confirm `I stopped` and fresh J0, then send `H`.
3. If already **J2**, skip redundant homing.
4. If **J3 is seen BEFORE any homing/movement in this launch**, wait for fresh `/receptionist_arm/safety_clear`, `/receptionist_arm/base_stationary`, `/receptionist_arm/gripper_empty`, fresh `I control Serial` and J3, then automatically send **ONE `R`**. After ESP32 confirms `I fault cleared` AND fresh `J0`, automatically send `X`, wait for stop acknowledgement, then `H`. **No manual approval topic for this one startup reset.**
5. If J3 occurs during/after homing, after the first R, or after pointing begins: **FAILED / STOP**, send best-effort `X` if motion was active and send **NO second `R`**.
6. After successful home, wait for a fresh `/receptionist/seat_facing_ready=True`, a stationary base and safety prerequisites; then run sequential joint pointing commands and publish `/receptionist_arm/pointing_done=True` on verified arrival.

**This does not unconditionally clear unknown hardware faults:** startup recovery is single-shot, requires independent healthy-base/safety inputs, and does not bypass subsequent faults. `R` resets an error flag without repairing a joint obstruction. `X` is NOT a physical emergency stop. The proposed `A3=-0.50 rad` pointing path is NOT physically validated.

## Install / test

```bash
cd ~/Downloads
unzip -o WeiHeng_Receptionist_Arm_Startup_J3_OneShot_2026-11-23.zip
cd WeiHeng_Receptionist_Arm_Startup_J3_OneShot_2026-11-23
sudo apt install -y python3-serial python3-colcon-common-extensions
bash scripts/install.sh
PYTHONPATH=ros2_ws/src/receptionist_arm python3 -m unittest discover -s ros2_ws/src/receptionist_arm/test -v
bash scripts/run_simulation.sh
```

Only after supervised physical commissioning and a valid approval receipt: `bash scripts/run_live.sh serial_port:=/dev/serial/by-id/<ACTUAL_ARM_DEVICE>`.

## ROS interface

| Direction | ROS topic | Message |
|---|---|---|
| SUB | `/receptionist_arm/safety_clear` | Bool, live external clearance and hardware supervision |
| SUB | `/receptionist_arm/base_stationary` | Bool, true only when base is stationary |
| SUB | `/receptionist_arm/gripper_empty` | Bool, empty arm/gripper |
| SUB | `/receptionist/seat_facing_ready` | Bool, real navigation confirms designated seat facing |
| PUB | `/receptionist_arm/status` | String JSON incl. `startup_auto_reset_consumed` |
| PUB | `/receptionist_arm/recovery_required` | Bool, fault hold awaiting ready inputs |
| PUB | `/receptionist_arm/pointing_done` | Bool latched after verified pose |
| PUB | `/receptionist_arm/moving` | Bool |
| PUB | `/receptionist_arm/raw_serial` | String serial diagnostics |
| PUB | `/arm_pose_preview/joint_states` | JointState, valid J2 only |

There is **no** `/receptionist_arm/authorized_fault_reset` subscriber in this edition. Unverified collisions, E-stop conditions and persistent errors are never overridden.

## Files

- `PROMPT_FOR_FRIEND_CODEX.md` — exact integration instructions and Codex prompt.
- `docs/STATE_MACHINE.md`, `docs/RECOVERY_POLICY.md` — startup/second fault transitions.
- `docs/PHYSICAL_COMMISSIONING.md` — mandatory real-arm validation before unattended live motion.
- `ros2_ws/src/receptionist_arm/receptionist_arm/node.py` — independent serial ROS 2 controller.
- `ros2_ws/src/receptionist_arm/test/` — unit tests, no motors used.

**Limitations:** Tests are simulated; no actual hardware test has been performed. ESP32 firmware/physical wiring must match the `J/I/F/X/R/H/A` protocol; ROS 2 source and current Arm port must be verified on the friend's computer.
