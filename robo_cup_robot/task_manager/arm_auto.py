"""Automatic arm run: home, then go to the pointing pose (no prompts).

Uses the live receptionist_arm node (it owns the arm serial port) and the same
ArmSupervisor the Receptionist task uses. The base must be parked; base
stillness comes from real /odom.

    RECEPTIONIST_ARM_SAFETY_CONFIRMED=1 RECEPTIONIST_ARM_GRIPPER_EMPTY=1 \\
        python -m robo_cup_robot.task_manager.arm_auto
"""

import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor

from robo_cup_robot.task_manager.arm_interface import ArmSupervisor


def show(arm, label):
    status = arm.status() or {}
    print(f"[{label}] phase={status.get('phase')} fw_state={status.get('firmware_state')} "
          f"step={status.get('step')}/{status.get('step_total')} error={status.get('error') or '-'}",
          flush=True)


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--retract", action="store_true", help="after pointing, go back to the home pose")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("receptionist_arm_auto")
    arm = ArmSupervisor(node)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        if not (arm.operator_safety and arm.operator_gripper_empty):
            raise SystemExit("Set RECEPTIONIST_ARM_SAFETY_CONFIRMED=1 and RECEPTIONIST_ARM_GRIPPER_EMPTY=1.")
        deadline = time.monotonic() + 15
        while arm.status() is None and time.monotonic() < deadline:
            time.sleep(0.2)
        if arm.status() is None:
            raise SystemExit("No /receptionist_arm/status: start the live arm node first.")
        show(arm, "start")

        print("Homing automatically...", flush=True)
        deadline = time.monotonic() + 240
        while time.monotonic() < deadline:
            if arm.wait_homed(timeout=3.0):
                break
            show(arm, "homing")
            if (arm.status() or {}).get("phase") == "FAILED":
                raise SystemExit("Arm FAILED during homing; see the arm node log.")
        else:
            raise SystemExit("Homing did not finish in 240 s.")
        show(arm, "homed")

        print("Moving to the pointing pose automatically...", flush=True)
        done, reason = arm.point_at_seat(timeout=600)
        show(arm, "end")
        print(f"pointing_done: {done} ({reason})", flush=True)
        if args.retract and done:
            print("Retracting to the home pose automatically...", flush=True)
            ok, reason = arm.retract(timeout=180)
            show(arm, "retracted")
            print(f"retract: {ok} ({reason})", flush=True)
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
