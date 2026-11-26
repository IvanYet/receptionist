"""Supervised live check of the real receptionist arm (robot base stays parked).

Runs ONLY the receptionist-side ArmSupervisor against the live arm node
(scripts/run_live.sh). Uses real /odom and /scan_raw, so the robot bringup
(LiDAR + wheel bridge) must be running and the base must be still.

Nothing moves unless ALL of these are true:
  * arm node started with run_live.sh and a fully signed hardware_approval.json
  * RECEPTIONIST_ARM_SAFETY_CONFIRMED=1 and RECEPTIONIST_ARM_GRIPPER_EMPTY=1
  * you type the confirmation words below, standing at the physical E-stop

    RECEPTIONIST_ARM_SAFETY_CONFIRMED=1 RECEPTIONIST_ARM_GRIPPER_EMPTY=1 \\
        python -m robo_cup_robot.task_manager.arm_live_check
"""

import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor

from robo_cup_robot.task_manager.arm_interface import ArmSupervisor


def show(arm, label):
    status = arm.status() or {}
    print(f"[{label}] phase={status.get('phase')} fw_state={status.get('firmware_state')} "
          f"source={status.get('source')} safety_fresh={status.get('safety_fresh')} "
          f"error={status.get('error') or '-'}")


def main():
    rclpy.init()
    node = rclpy.create_node("receptionist_arm_live_check")
    arm = ArmSupervisor(node, enabled=False)  # nothing may move before typed HOME
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        if not (arm.operator_safety and arm.operator_gripper_empty):
            raise SystemExit("Operator confirmations not set; refusing.")
        print("Waiting for the live arm node status...")
        deadline = time.monotonic() + 15
        while arm.status() is None and time.monotonic() < deadline:
            time.sleep(0.2)
        if arm.status() is None:
            raise SystemExit("No /receptionist_arm/status. Start scripts/run_live.sh first.")
        if arm.status().get("dry_run"):
            raise SystemExit("Arm node is in DRY RUN; this check is for the live arm.")
        show(arm, "start")
        print(f"Base stationary: {arm.base_stationary()}   LiDAR front clear: {arm.front_clear()}")

        if input("\nStep 1 HOMING. Area clear, hand on E-stop? Type HOME to allow: ").strip() != "HOME":
            raise SystemExit("Not confirmed; stopping.")
        arm.enable(True)
        print("Supervision enabled; the arm node now homes on its own (X then H).")
        while True:
            show(arm, "homing")
            if arm.wait_homed(timeout=2.0):
                break
            if (arm.status() or {}).get("phase") == "FAILED":
                raise SystemExit("Arm FAILED during homing (see run_live.sh log). Stopping.")
        show(arm, "homed")

        if input("\nStep 2 POINTING (7 joint moves). Path clear, hand on E-stop? Type POINT: ").strip() != "POINT":
            raise SystemExit("Not confirmed; arm stays homed.")
        done, reason = arm.point_at_seat(timeout=600)
        show(arm, "pointing")
        print(f"pointing_done: {done} ({reason})")
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
