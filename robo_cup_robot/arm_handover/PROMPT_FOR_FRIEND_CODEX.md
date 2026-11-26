# PROMPT FOR FRIEND'S CODEX — Single-Shot Automatic Startup J3 Recovery

**First extract this ZIP and read this entire file, `README_START_HERE.md`, `docs/STATE_MACHINE.md`, `docs/RECOVERY_POLICY.md`, `docs/PHYSICAL_COMMISSIONING.md`, the ROS source, and all tests before editing the receptionist task.**

You are integrating a separate ROS 2 Humble receptionist arm controller. The existing receptionist project does not use the Arm ESP32 USB serial connection; this package exclusively opens that separate serial port (pyserial 115200) and publishes feedback. Never start another Arm serial owner in parallel. Do not modify the working C21N bag-pickup controller, camera pipeline, or Base/Master controller.

## Required behavior (after physical commissioning)

- Start the standalone node and keep fresh safety, base-stationary and empty-gripper publishers supplied from the actual robot state.
- At initial `J0`: automatic `X` and wait for `I stopped` and fresh J0, then `H`.
- **At initial J3 before this node has commanded homing or arm movement: automatically send one `R` once fresh serial authority (`I control Serial`), fresh J3, base-stationary, empty gripper and safety-clear are present.** Wait for `I fault cleared` + fresh `J0`; then automatically `X` (confirm stop) and `H` (confirm J2). There is no human-authorization topic or manual R needed for this single startup recovery.
- **If J3 or physical `F` recurs during/after homing, or if the first reset never acknowledges:** fail/stop, no repeat `R`, no pointing completion. If a fault occurs after the arm was already homed, do not auto-reset.
- After reaching valid homed state, await a fresh seat-facing confirmation from navigation. Only point while base is stationary and supervisory conditions remain fresh. Run seven sequential joint-target steps with measured J2 feedback, publish `pointing_done` only when settled. Current proposed pointing target `[1.06,-0.4,0.9,-0.5,-0.2]`; **NOT commissioned**, must validate wrist orientation/full swept clearance and the old base-shield collision region first.
- Send ESP32 feedback to `/receptionist_arm/raw_serial`, publish status/error and never report done on failure. `X` decelerates but is not a physical E-stop. `R` does not cure physical faults; do not defeat an actual emergency stop.

## ROS wiring

SUB Bool: `/receptionist_arm/safety_clear`, `/receptionist_arm/base_stationary`, `/receptionist_arm/gripper_empty`, `/receptionist/seat_facing_ready`.
PUB: `/receptionist_arm/status` (JSON String), `/receptionist_arm/recovery_required` Bool, `/receptionist_arm/moving` Bool, `/receptionist_arm/pointing_done` latched Bool, `/receptionist_arm/raw_serial` String, valid J2 `/arm_pose_preview/joint_states` JointState.

The receptionist navigation integration must publish seat-facing from measured robot orientation and stationary state, not a fixed timer. When it moves or target changes, seat-facing becomes false. Start speech only after pointing_done is true. Do not simulate healthy supervision in live mode.

## Test/integrate

```bash
cd ~/Downloads
unzip -o WeiHeng_Receptionist_Arm_Startup_J3_OneShot_2026-11-23.zip
cd WeiHeng_Receptionist_Arm_Startup_J3_OneShot_2026-11-23
sudo apt install -y python3-serial python3-colcon-common-extensions
bash scripts/install.sh
PYTHONPATH=ros2_ws/src/receptionist_arm python3 -m unittest discover -s ros2_ws/src/receptionist_arm/test -v
bash scripts/run_simulation.sh
```

Test scenario A: J0 → X → H → J2. Scenario B: startup J3 → one R → confirmed J0 → X → H → J2. Scenario C: second J3 after attempted recovery → FAILED; no second R. Test stale startup safety, missing R ack, missing X ack, serial fault and RC/ROS takeover. No live motion until the physical pointing sweep is approved under actual installed hardware and physical E-stop tested.

Return your changes, exact topic hookups, port identity, test logs, any hardware observations, and remaining commissioning items to the project owner. Do NOT claim a real autonomous gesture was demonstrated based on simulation tests.
