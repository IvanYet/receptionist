"""Print the robot's current pose on the map as a waypoint dict (x, y, yaw).

Reads the map -> base_footprint transform (AMCL localisation must be set).

    python -m robo_cup_robot.task_manager.current_pose
"""

import math
import time

import rclpy
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node("current_pose_reader")
    buffer = Buffer()
    TransformListener(buffer, node)
    deadline = time.monotonic() + 5.0
    transform = None
    while time.monotonic() < deadline and transform is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            transform = buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:
            transform = None
    if transform is None:
        raise SystemExit("No map -> base_footprint transform. Is Nav2 running and the robot localised?")
    t, q = transform.transform.translation, transform.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    print(f'{{"x": {t.x:.4f}, "y": {t.y:.4f}, "yaw": {yaw:.4f}}}   ({math.degrees(yaw):.0f} deg)')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
