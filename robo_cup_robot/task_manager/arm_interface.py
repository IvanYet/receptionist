"""Receptionist side of the standalone receptionist_arm ROS 2 controller.

The arm node (navigation/src/receptionist_arm) is the ONLY owner of the arm
ESP32 serial port. This module never opens that port; it only:

  publishes  /receptionist_arm/safety_clear      Bool  operator confirmation (+ LiDAR front clearance if RECEPTIONIST_ARM_LIDAR_CHECK=1)
             /receptionist_arm/base_stationary   Bool  measured from /odom (not a timer)
             /receptionist_arm/gripper_empty     Bool  operator confirmation (the receptionist never grips)
             /receptionist/seat_facing_ready     Bool  task has faced the seat AND the base is measured still
  listens to /receptionist_arm/status, /receptionist_arm/pointing_done

Operator confirmations are environment variables, default OFF, so the arm can
never move unless someone deliberately enables it after physical commissioning:
  RECEPTIONIST_ARM_SAFETY_CONFIRMED=1   area/E-stop checked by a person
  RECEPTIONIST_ARM_GRIPPER_EMPTY=1      gripper verified empty
"""

import json
import math
import os
import threading
import time

# Real driving is >= 0.1 m/s and turning >= 0.3 rad/s. Arm motion shakes the
# base (measured: wheels 0.005 m/s, gyro 0.0203 rad/s for one sample when the
# arm started homing), so "moving" needs clearly larger values for a few
# readings in a row.
MOVING_LINEAR = 0.03        # m/s
MOVING_ANGULAR = 0.15       # rad/s
MOVING_SAMPLES = 3          # consecutive /odom readings (~0.15 s at 20 Hz)
STATIONARY_HOLD_S = 0.5
FRESH_S = 0.5
FRONT_HALF_ANGLE = math.radians(60)
SELF_RETURN_M = 0.25        # raw LiDAR returns closer than this are the robot itself
FRONT_CLEARANCE_M = 0.60


def _env_true(name):
    return os.getenv(name, "0").strip().lower() in ("1", "true", "yes")


class ArmSupervisor:
    def __init__(self, ros_node, front_clearance_m=FRONT_CLEARANCE_M, enabled=True):
        from geometry_msgs.msg import Twist  # noqa: F401  (ensures ROS msgs are importable)
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import Bool, String

        self._Bool = Bool
        self._lock = threading.Lock()
        self.front_clearance_m = float(front_clearance_m)
        self.operator_safety = _env_true("RECEPTIONIST_ARM_SAFETY_CONFIRMED")
        self.operator_gripper_empty = _env_true("RECEPTIONIST_ARM_GRIPPER_EMPTY")
        # Extra LiDAR front-clearance gate (not part of the arm handover); off unless enabled.
        self.lidar_check = _env_true("RECEPTIONIST_ARM_LIDAR_CHECK")
        self._odom_at = 0.0
        self._still_since = None
        self._moving_samples = 0
        self._scan_at = 0.0
        self._front_min = None
        self._seat_facing = False
        self._status = None
        self._status_at = 0.0
        self._done = False
        # While disabled, safety_clear and gripper_empty are published as False,
        # so the arm node cannot start homing or moving.
        self._enabled = bool(enabled)

        node = ros_node
        node.create_subscription(Odometry, "/odom", self._on_odom, 20)
        node.create_subscription(LaserScan, "/scan_raw", self._on_scan, 5)
        node.create_subscription(String, "/receptionist_arm/status", self._on_status, 10)
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Bool, "/receptionist_arm/pointing_done", self._on_done, latch)
        self._pubs = {
            "safety": node.create_publisher(Bool, "/receptionist_arm/safety_clear", 10),
            "stationary": node.create_publisher(Bool, "/receptionist_arm/base_stationary", 10),
            "gripper": node.create_publisher(Bool, "/receptionist_arm/gripper_empty", 10),
            "seat": node.create_publisher(Bool, "/receptionist/seat_facing_ready", 10),
            "retract": node.create_publisher(Bool, "/receptionist_arm/retract_request", 10),
        }
        self._retract = False
        node.create_timer(0.2, self._publish)
        if not (self.operator_safety and self.operator_gripper_empty):
            print("[ARM] Operator confirmations not set; the arm will stay still "
                  "(set RECEPTIONIST_ARM_SAFETY_CONFIRMED=1 and RECEPTIONIST_ARM_GRIPPER_EMPTY=1 "
                  "only after physical commissioning).")

    # ---------- measured robot state ----------
    def _on_odom(self, msg):
        twist = msg.twist.twist
        over = abs(twist.linear.x) > MOVING_LINEAR or abs(twist.angular.z) > MOVING_ANGULAR
        now = time.monotonic()
        with self._lock:
            self._odom_at = now
            self._moving_samples = self._moving_samples + 1 if over else 0
            if self._moving_samples >= MOVING_SAMPLES:
                self._still_since = None
                self._seat_facing = False  # base moved: the seat facing is no longer valid
            elif self._still_since is None and not over:
                self._still_since = now

    def _on_scan(self, msg):
        front = []
        for index, distance in enumerate(msg.ranges):
            angle = math.atan2(math.sin(msg.angle_min + index * msg.angle_increment),
                               math.cos(msg.angle_min + index * msg.angle_increment))
            if abs(angle) <= FRONT_HALF_ANGLE and math.isfinite(distance) and distance > SELF_RETURN_M:
                front.append(distance)
        with self._lock:
            self._scan_at = time.monotonic()
            self._front_min = min(front) if front else float("inf")

    def _on_status(self, msg):
        try:
            status = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        with self._lock:
            self._status, self._status_at = status, time.monotonic()

    def _on_done(self, msg):
        with self._lock:
            self._done = bool(msg.data)

    def base_stationary(self):
        now = time.monotonic()
        with self._lock:
            return (now - self._odom_at <= FRESH_S and self._still_since is not None
                    and now - self._still_since >= STATIONARY_HOLD_S)

    def front_clear(self):
        with self._lock:
            return (time.monotonic() - self._scan_at <= FRESH_S and self._front_min is not None
                    and self._front_min >= self.front_clearance_m)

    def _publish(self):
        stationary = self.base_stationary()
        with self._lock:
            seat = self._seat_facing and stationary
        with self._lock:
            enabled = self._enabled
        values = {
            "safety": enabled and self.operator_safety and (not self.lidar_check or self.front_clear()),
            "stationary": stationary,
            "gripper": enabled and self.operator_gripper_empty,
            "seat": seat,
            "retract": self._retract and stationary,
        }
        for key, value in values.items():
            self._pubs[key].publish(self._Bool(data=bool(value)))

    # ---------- task API ----------
    def enable(self, enabled=True):
        """Allow (or forbid) the arm to home/move by publishing true safety inputs."""
        with self._lock:
            self._enabled = bool(enabled)

    def status(self):
        with self._lock:
            fresh = time.monotonic() - self._status_at <= 3.0
            return dict(self._status) if fresh and self._status else None

    def available(self):
        """True when the arm node is running and has not failed."""
        status = self.status()
        return status is not None and status.get("phase") != "FAILED"

    def wait_homed(self, timeout=180.0):
        """Wait until the arm has homed (or has nothing to do), before the base drives.

        The arm node fails closed if the base moves while it is homing, so the
        task must not drive until this returns. Returns True when homed/done.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self.status()
            if status is None or status.get("phase") == "FAILED":
                return False
            if status.get("phase") in ("WAIT_SEAT", "MOVING", "DONE"):
                return True
            time.sleep(0.2)
        return False

    def retract(self, timeout=120.0):
        """Move the arm from the pointing pose back to the home pose.

        Returns (done, reason). The base must stay still until this returns;
        afterwards the arm can point again. Nothing to do unless pointing is DONE.
        """
        status = self.status()
        if status is None:
            return False, "arm node not running"
        if status.get("phase") == "FAILED":
            return False, "arm failed: " + str(status.get("error", ""))
        if status.get("phase") != "DONE":
            return True, f"nothing to retract (phase {status.get('phase')})"
        with self._lock:
            self._retract = True
        deadline = time.monotonic() + timeout
        try:
            while time.monotonic() < deadline:
                phase = (self.status() or {}).get("phase")
                if phase == "WAIT_SEAT":
                    return True, "retracted to home pose"
                if phase == "FAILED":
                    return False, "arm failed: " + str((self.status() or {}).get("error", ""))
                time.sleep(0.1)
            return False, f"retract not finished within {timeout:.0f}s"
        finally:
            with self._lock:
                self._retract = False

    def set_seat_facing(self, facing):
        with self._lock:
            self._seat_facing = bool(facing)

    def point_at_seat(self, timeout=40.0):
        """Announce seat facing and wait for the arm to finish pointing.

        Returns (done, reason). Never raises; the task continues either way.
        """
        if not self.available():
            return False, "arm node not running or failed"
        self.set_seat_facing(True)
        deadline = time.monotonic() + timeout
        try:
            while time.monotonic() < deadline:
                with self._lock:
                    done = self._done
                status = self.status() or {}
                if done:
                    return True, "pointing_done"
                if status.get("phase") == "FAILED":
                    return False, "arm failed: " + str(status.get("error", ""))
                time.sleep(0.1)
            return False, f"no pointing_done within {timeout:.0f}s (phase {status.get('phase')})"
        finally:
            self.set_seat_facing(False)
