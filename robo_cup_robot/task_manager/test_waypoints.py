"""Drive the task's waypoints with Nav2 (door -> table -> table backward -> seats).

Uses the same ReceptionistMonitor.navigate_to_pose as the task, times each
leg and saves a camera snapshot on arrival to seat_test_results/.

    python -m robo_cup_robot.task_manager.test_waypoints
"""

import threading
import time
from pathlib import Path

import cv2

import robo_cup_robot.task_manager.main as task
from robo_cup_robot.vision.image_utils import image_msg_to_numpy
from robo_cup_robot.vision.receptionist_monitor import ReceptionistMonitor

OUT = Path(__file__).resolve().parents[2] / "seat_test_results"
LEGS = [("door", task.DOOR_POSE), ("table", task.TABLE_POSE),
        ("table_backward", task.TABLE_BACKWARD_POSE), ("seats", task.SEATING_AREA_POSE)]


def main():
    from sensor_msgs.msg import Image
    monitor = ReceptionistMonitor()
    if not monitor.start():
        raise SystemExit("ROS monitor did not start")
    latest = {}
    lock = threading.Lock()

    def on_image(message):
        with lock:
            latest["msg"] = message

    monitor._node.create_subscription(Image, "/camera/camera/color/image_raw", on_image, 2)
    if not monitor.wait_for_navigation(timeout=30.0):
        raise SystemExit("Nav2 is not ready")
    OUT.mkdir(exist_ok=True)
    results = []
    for name, pose in LEGS:
        print(f"-> {name} {pose}", flush=True)
        started = time.monotonic()
        ok = monitor.navigate_to_pose(**pose)
        seconds = time.monotonic() - started
        time.sleep(1.0)
        with lock:
            message = latest.get("msg")
        if message is not None:
            cv2.imwrite(str(OUT / f"arrive_{name}.jpg"), image_msg_to_numpy(message, "bgr8"))
        print(f"   {'REACHED' if ok else 'FAILED'} in {seconds:.1f}s", flush=True)
        results.append((name, ok, seconds))
        if not ok:
            break
    print("\nSUMMARY")
    for name, ok, seconds in results:
        print(f"  {name:15s} {'ok' if ok else 'FAILED'}  {seconds:5.1f}s")
    print(f"  total {sum(r[2] for r in results):.1f}s")
    monitor.stop()


if __name__ == "__main__":
    main()
