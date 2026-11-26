"""Dry-run check of the receptionist <-> receptionist_arm hookup (no hardware).

Run with ROS_DOMAIN_ID=59 next to `scripts/run_simulation.sh` (dry_run arm node).
Publishes FAKE /odom and /scan_raw so the real ArmSupervisor logic decides
base_stationary / safety_clear, then checks the arm only points when the base
is still, the front is clear and the operator flags are set.

    ROS_DOMAIN_ID=59 RECEPTIONIST_ARM_SAFETY_CONFIRMED=1 RECEPTIONIST_ARM_GRIPPER_EMPTY=1 \\
        python -m robo_cup_robot.task_manager.test_arm_dry_run
"""

import math
import os
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import LaserScan

from robo_cup_robot.task_manager.arm_interface import ArmSupervisor


def main():
    os.environ["RECEPTIONIST_ARM_LIDAR_CHECK"] = "1"  # this test also checks the optional LiDAR gate
    if os.getenv("ROS_DOMAIN_ID") != "59":
        raise SystemExit("Refusing to run: set ROS_DOMAIN_ID=59 (dry-run domain), never the robot's domain.")
    rclpy.init()
    node = rclpy.create_node("receptionist_arm_dry_run_check")
    arm = ArmSupervisor(node)
    odom_pub = node.create_publisher(Odometry, "/odom", 10)
    scan_pub = node.create_publisher(LaserScan, "/scan_raw", 10)
    # Start "driving" so the simulated arm cannot home before the checks below.
    fake = {"moving": True, "obstacle_m": None}

    def publish_fake():
        odom = Odometry()
        odom.twist.twist.angular.z = 0.4 if fake["moving"] else 0.0
        odom_pub.publish(odom)
        scan = LaserScan()
        scan.angle_min, scan.angle_max = -math.pi, math.pi
        scan.angle_increment = math.radians(1.0)
        scan.ranges = [3.0] * 360
        if fake["obstacle_m"] is not None:
            scan.ranges[180] = fake["obstacle_m"]  # straight ahead
        scan_pub.publish(scan)

    node.create_timer(0.05, publish_fake)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    print("Waiting for the dry-run arm node status...")
    deadline = time.monotonic() + 15
    while arm.status() is None and time.monotonic() < deadline:
        time.sleep(0.2)
    if arm.status() is None:
        raise SystemExit("No /receptionist_arm/status on domain 59. Start scripts/run_simulation.sh first.")

    results = []

    def check(name, condition):
        results.append((name, condition))
        print(f"  {'PASS' if condition else 'FAIL'}  {name}")

    # The arm homes as soon as all inputs are healthy, and fails closed if the
    # base moves during homing, so the unsafe cases are checked BEFORE homing.
    print("1) Base turning: arm must not start homing")
    fake["moving"] = True
    time.sleep(1.5)
    check("moving -> base not stationary", not arm.base_stationary())
    check("arm still waiting", (arm.status() or {}).get("phase") == "WAIT_SAFETY")

    print("2) Base still but obstacle 0.4 m ahead: still no homing")
    fake["moving"], fake["obstacle_m"] = False, 0.4
    time.sleep(1.5)
    check("front blocked -> safety not clear", not arm.front_clear())
    check("arm still waiting", (arm.status() or {}).get("phase") == "WAIT_SAFETY")

    print("3) Still + clear: arm homes; task waits for it before driving")
    fake["obstacle_m"] = None
    homed = arm.wait_homed(timeout=30)
    check("arm homed (WAIT_SEAT)", homed)

    print("4) Seat faced: arm points; speech would start only after pointing_done")
    started = time.monotonic()
    done, reason = arm.point_at_seat(timeout=60)
    print(f"     point_at_seat -> {done} ({reason}) after {time.monotonic() - started:.1f}s; "
          f"arm phase {(arm.status() or {}).get('phase')}")
    check("pointing_done received", done)

    print("5) Retract back to the home pose, then point again (guest 2)")
    done, reason = arm.retract(timeout=60)
    print(f"     retract -> {done} ({reason}); arm phase {(arm.status() or {}).get('phase')}")
    check("retracted (WAIT_SEAT)", done and (arm.status() or {}).get("phase") == "WAIT_SEAT")
    done, reason = arm.point_at_seat(timeout=60)
    check("pointed again after retract", done)

    passed = sum(ok for _, ok in results)
    print(f"\n{passed}/{len(results)} checks passed")
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
