"""Enroll one person in the running vision node (nearest new person facing the camera).

The identity stays in the vision node's memory until that node restarts.

    python -m robo_cup_robot.task_manager.enroll_guest --guest guest_1
"""

import argparse
import time

from robo_cup_robot.vision.receptionist_monitor import ReceptionistMonitor


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--guest", default="guest_1")
    parser.add_argument("--wait", type=float, default=120.0, help="seconds to wait for someone to appear")
    args = parser.parse_args()

    monitor = ReceptionistMonitor()
    if not monitor.start():
        raise SystemExit("ROS monitor did not start")
    if not monitor.wait_for_identity_ready(timeout=60.0):
        raise SystemExit("Vision node not ready")
    print("Waiting for someone in front of the camera...")
    deadline = time.monotonic() + args.wait
    while time.monotonic() < deadline:
        with monitor._lock:
            if monitor._fast_people:
                break
        time.sleep(0.2)
    else:
        raise SystemExit("Nobody appeared in front of the camera")
    print(f"Enrolling {args.guest}: stand ~1.5 m away, closest to the robot, facing the camera.")
    ok = monitor.enroll_guest_identity(args.guest, timeout=35.0)
    print(f"RESULT: {args.guest} {'ENROLLED' if ok else 'NOT enrolled'}")
    monitor.stop()


if __name__ == "__main__":
    main()
