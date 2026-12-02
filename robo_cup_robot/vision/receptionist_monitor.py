"""ROS 2 monitor for receptionist identity, camera status, and Nav2."""

import json
import math
import threading
import time


class ReceptionistMonitor:
    """Keep recent person identity and system status from ROS topics."""

    def __init__(self, topic="/robot/vision/receptionist_data"):
        self.topic = topic
        self._lock = threading.Lock()
        self._received = threading.Event()
        self._description_received = threading.Event()
        self._vision_status_received = threading.Event()
        self._identity_status_received = threading.Event()
        self._people = None
        self._seats = None
        self._last_vision_message_at = 0.0
        self._vision_sequence = 0
        self._vision_status = {"camera_ready": False, "vlm_status": "unknown"}
        self._identity_status = {}
        self._description = None
        self._node = None
        self._executor = None
        self._thread = None
        self._rclpy = None
        self._navigate_to_pose = None
        self._spin = None
        self._camera_fx = None
        self._camera_cx = None
        self._fast_people = []
        self._fast_image_width = None
        self._fast_people_at = 0.0
        self._cmd_vel_publisher = None
        self._odom_yaw = None
        self._odom_at = 0.0

    def start(self):
        """Start a ROS 2 subscriber thread; return False when ROS is unavailable."""
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from std_msgs.msg import String
            from sensor_msgs.msg import CameraInfo
        except ImportError as exc:
            print(f"[VISION] ROS 2 Python packages unavailable: {exc}")
            return False

        try:
            if not rclpy.ok():
                rclpy.init(args=None)
            self._rclpy = rclpy
            self._node = rclpy.create_node("robocup_edu_receptionist_monitor")
            self._node.create_subscription(String, self.topic, self._on_message, 10)
            self._node.create_subscription(
                CameraInfo, "/camera/camera/color/camera_info", self._on_camera_info, 10
            )
            self._node.create_subscription(
                String, "/robot/vision/description", self._on_description, 10
            )
            self._node.create_subscription(
                String, "/robot/vision/status", self._on_vision_status, 10
            )
            self._node.create_subscription(
                String, "/robot/vision/identity_status", self._on_identity_status, 10
            )
            self._identity_command_publisher = self._node.create_publisher(
                String, "/robot/vision/identity_command", 10
            )
            self._describe_publisher = self._node.create_publisher(
                String, "/robot/vision/describe_request", 10
            )
            # FACE (1 Dec, additive): Wei Heng V3.2 yellow face, see robo_cup_robot/face.
            self._face_string = String
            self.face_expression_pub = self._node.create_publisher(String, '/robot/face/expression', 10)
            self.face_task_event_pub = self._node.create_publisher(String, '/robot/face/task_event', 10)
            self._node.create_subscription(
                String, "/robot/vision/people_fast", self._on_people_fast, 10
            )
            self._guest_descriptions = {}
            self._node.create_subscription(
                String, "/robot/vision/guest_description", self._on_guest_description, 10
            )
            # DOOR TRIGGER (2 Dec): "go" / "guest_here" from the control panel.
            self._task_command = None
            self._node.create_subscription(String, "/robot/task/command", self._on_task_command, 10)
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import Odometry
            self._cmd_vel_publisher = self._node.create_publisher(Twist, "/cmd_vel", 10)
            self._node.create_subscription(Odometry, "/odom", self._on_odom, 20)
            from geometry_msgs.msg import PoseWithCovarianceStamped
            self._initial_pose_publisher = self._node.create_publisher(
                PoseWithCovarianceStamped, "/initialpose", 10
            )
            # RETURN TO START (2 Dec): latest AMCL map pose. AMCL latches it
            # (transient local), so the pose set in RViz is here right away.
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            self._amcl_pose = None
            self._node.create_subscription(
                PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl_pose,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE),
            )
            from nav2_msgs.action import NavigateToPose
            from rclpy.action import ActionClient
            self._navigate_to_pose = ActionClient(
                self._node, NavigateToPose, "/navigate_to_pose"
            )
            from nav2_msgs.action import Spin
            self._spin = ActionClient(self._node, Spin, "/spin")
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._executor.spin, daemon=True)
            self._thread.start()
            print(f"[VISION] Listening for guest identity data on {self.topic}")
            return True
        except Exception as exc:
            print(f"[VISION] Could not start the receptionist ROS monitor: {exc}")
            return False

    def _on_task_command(self, message):
        with self._lock:
            self._task_command = (str(message.data).strip(), time.monotonic())

    def take_task_command(self, name, max_age=5.0):
        """True (once) if the control panel sent command `name` in the last max_age seconds."""
        with self._lock:
            command = getattr(self, "_task_command", None)
            if command and command[0] == name and time.monotonic() - command[1] <= max_age:
                self._task_command = None
                return True
        return False

    def nearest_person_in_front(self, center_fraction=0.6, new_only=False, max_age=1.0):
        """Distance (m) of the closest non-seated person in the middle of the camera view, or None.

        center_fraction: share of the image width (centred) that counts as "in front".
        new_only: skip people already enrolled as a guest or the host.
        """
        with self._lock:
            people = list(self._people or [])
            age = time.monotonic() - self._last_vision_message_at
            width = self._fast_image_width or 640
        if age > max_age:
            return None
        low, high = width * (1 - center_fraction) / 2, width * (1 + center_fraction) / 2
        distances = [
            float(person["distance_meters"]) for person in people
            if isinstance(person.get("distance_meters"), (int, float)) and person["distance_meters"] > 0
            and person.get("center_pixel_x") is not None and low <= person["center_pixel_x"] <= high
            and person.get("posture") != "sitting"
            and not (new_only and person.get("guest_id"))
        ]
        return min(distances) if distances else None

    def _on_amcl_pose(self, message):
        pose = message.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._amcl_pose = {"x": pose.position.x, "y": pose.position.y, "yaw": yaw}

    def current_map_pose(self):
        """Latest AMCL pose as {"x", "y", "yaw"} in the map frame, or None if none yet."""
        pose = getattr(self, "_amcl_pose", None)
        return dict(pose) if pose else None

    def set_initial_pose(self, x, y, yaw, timeout=2.0):
        """Publish the configured map pose for AMCL when Nav2 is listening."""
        publisher = getattr(self, "_initial_pose_publisher", None)
        if self._node is None or publisher is None:
            print("[NAV] ROS is unavailable; cannot publish the initial pose.")
            return False

        deadline = time.monotonic() + timeout
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.1)
        if publisher.get_subscription_count() == 0:
            print("[NAV] No /initialpose subscriber found; skipping the pose estimate.")
            return False

        from geometry_msgs.msg import PoseWithCovarianceStamped

        for _ in range(3):
            message = PoseWithCovarianceStamped()
            message.header.stamp = self._node.get_clock().now().to_msg()
            message.header.frame_id = "map"
            message.pose.pose.position.x = float(x)
            message.pose.pose.position.y = float(y)
            message.pose.pose.position.z = 0.0
            message.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
            message.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
            message.pose.covariance[0] = 0.25
            message.pose.covariance[7] = 0.25
            message.pose.covariance[35] = 0.0685
            publisher.publish(message)
            time.sleep(0.2)

        print(f"[NAV] Published initial pose placeholder: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f} rad")
        return True

    def wait_for_navigation(self, timeout=30.0):
        """Wait until Nav2 exposes its NavigateToPose action server."""
        client = self._navigate_to_pose
        if client is None:
            print("[NAV] Navigation action client is unavailable.")
            return False
        ready = client.wait_for_server(timeout_sec=timeout)
        if not ready:
            print("[NAV] Timed out waiting for /navigate_to_pose.")
        return ready

    def wait_for_vision_ready(self, timeout=130.0):
        """Wait until the vision node reports a live camera and ready VLM."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            if not self._vision_status_received.wait(min(remaining, 0.5)):
                continue
            with self._lock:
                status = dict(self._vision_status)
            if status.get("camera_ready") and status.get("vlm_status") == "ready":
                return True
            if status.get("vlm_status") in ("unavailable", "disabled"):
                print(f"[VISION] Vision readiness failed: {status}")
                return False
            self._vision_status_received.clear()
        return False

    def wait_for_identity_ready(self, timeout=60.0):
        """Require a live camera and loaded OSNet model before starting guests."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._vision_status_received.wait(min(0.5, max(0.0, deadline - time.monotonic())))
            with self._lock:
                status = dict(self._vision_status)
            if status.get("camera_ready") and status.get("identity_model_ready"):
                return True
            self._vision_status_received.clear()
        print("[VISION] Camera or OSNet identity model did not become ready.")
        return False

    def navigate_to_pose(self, x, y, yaw, timeout=180.0):
        """Send one map-frame Nav2 goal and wait for its result."""
        if self._node is None or self._navigate_to_pose is None:
            print("[NAV] ROS navigation is unavailable.")
            return False
        if not self.wait_for_navigation(timeout=10.0):
            return False

        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import NavigateToPose
        from action_msgs.msg import GoalStatus

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self._node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)

        sent_event = threading.Event()
        sent_result = {}
        sent_future = self._navigate_to_pose.send_goal_async(goal)

        def on_goal_response(future):
            try:
                sent_result["handle"] = future.result()
            except Exception as exc:
                sent_result["error"] = exc
            finally:
                sent_event.set()

        sent_future.add_done_callback(on_goal_response)
        if not sent_event.wait(timeout=10.0):
            print("[NAV] Timed out waiting for Nav2 to accept the goal.")
            return False
        goal_handle = sent_result.get("handle")
        if goal_handle is None or not goal_handle.accepted:
            print(f"[NAV] Goal was rejected: {sent_result.get('error', 'no reason given')}")
            return False

        result_event = threading.Event()
        result_data = {}
        result_future = goal_handle.get_result_async()

        def on_result(future):
            try:
                result_data["result"] = future.result()
            except Exception as exc:
                result_data["error"] = exc
            finally:
                result_event.set()

        result_future.add_done_callback(on_result)
        if not result_event.wait(timeout=timeout):
            print("[NAV] Timed out waiting for the robot to reach its goal.")
            goal_handle.cancel_goal_async()
            return False

        result = result_data.get("result")
        succeeded = result is not None and result.status == GoalStatus.STATUS_SUCCEEDED
        if succeeded:
            print(f"[NAV] Reached goal: x={x:.2f}, y={y:.2f}, yaw={yaw:.3f} rad")
            return True
        print(f"[NAV] Goal did not succeed (status={getattr(result, 'status', 'unknown')}).")
        return False

    def _on_camera_info(self, message):
        if len(message.k) < 6 or message.k[0] <= 0:
            return
        with self._lock:
            self._camera_fx = float(message.k[0])
            self._camera_cx = float(message.k[2])

    def select_unenrolled_seated_person(self):
        """Find one visible, unknown person overlapping a detected occupied seat."""
        with self._lock:
            if time.monotonic() - self._last_vision_message_at > 6.0:
                return None
            people = list(self._people or [])
            seats = list(self._seats or [])

        occupied_seats = [
            seat for seat in seats
            if seat.get("status", "").lower() == "occupied seat"
            and isinstance(seat.get("bbox"), (list, tuple))
            and len(seat["bbox"]) == 4
        ]
        candidates = []
        for person in people:
            if (person.get("guest_id") is not None
                    or person.get("identity_state") not in ("UNENROLLED", "NEW_PERSON")
                    or person.get("posture") != "sitting"
                    or person.get("tracker_id") is None):
                continue
            box = person.get("bbox")
            if not isinstance(box, (list, tuple)) or len(box) != 4:
                continue
            px1, py1, px2, py2 = (float(value) for value in box)
            person_area = max(1.0, (px2 - px1) * (py2 - py1))
            for seat in occupied_seats:
                sx1, sy1, sx2, sy2 = (float(value) for value in seat["bbox"])
                intersection = max(0.0, min(px2, sx2) - max(px1, sx1)) * max(
                    0.0, min(py2, sy2) - max(py1, sy1)
                )
                if intersection / person_area >= 0.05:
                    candidates.append(person)
                    break
        unique = {person["tracker_id"]: person for person in candidates}
        if len(unique) != 1:
            return None
        return next(iter(unique.values()))

    def _spin_by(self, angle, timeout=25.0):
        client = self._spin
        if client is None or not client.wait_for_server(timeout_sec=5.0):
            print("[NAV] Nav2 Spin action server is unavailable.")
            return False

        from nav2_msgs.action import Spin
        from action_msgs.msg import GoalStatus

        goal = Spin.Goal()
        goal.target_yaw = float(angle)
        goal.time_allowance.sec = int(timeout)
        goal.time_allowance.nanosec = int((timeout - int(timeout)) * 1_000_000_000)
        accepted_event = threading.Event()
        accepted = {}
        future = client.send_goal_async(goal)

        def on_goal_response(done):
            try:
                accepted["handle"] = done.result()
            except Exception as exc:
                accepted["error"] = exc
            finally:
                accepted_event.set()

        future.add_done_callback(on_goal_response)
        if not accepted_event.wait(timeout=10.0):
            print("[NAV] Timed out waiting for Nav2 to accept the Spin goal.")
            return False
        handle = accepted.get("handle")
        if handle is None or not handle.accepted:
            print(f"[NAV] Spin goal was rejected: {accepted.get('error', 'no reason given')}")
            return False

        result_event = threading.Event()
        result_data = {}
        result_future = handle.get_result_async()

        def on_result(done):
            try:
                result_data["result"] = done.result()
            except Exception as exc:
                result_data["error"] = exc
            finally:
                result_event.set()

        result_future.add_done_callback(on_result)
        if not result_event.wait(timeout=timeout + 2.0):
            handle.cancel_goal_async()
            print("[NAV] Timed out while turning toward the host.")
            return False
        result = result_data.get("result")
        return result is not None and result.status == GoalStatus.STATUS_SUCCEEDED

    def face_and_enroll_host(self, host_id, timeout=35.0):
        """Face the unique unknown seated person, enroll that track, then restore heading."""
        person = self.select_unenrolled_seated_person()
        if person is None:
            print("[VISION] Could not uniquely identify an unenrolled person in an occupied seat.")
            return False
        tracker_id = int(person["tracker_id"])
        with self._lock:
            fx, cx = self._camera_fx, self._camera_cx
        if fx is None or cx is None:
            print("[VISION] Camera calibration is unavailable; cannot calculate host bearing.")
            return False

        total_turn = 0.0
        centered = False
        enrolled = False
        try:
            for _ in range(8):
                with self._lock:
                    current = next(
                        (item for item in (self._people or [])
                         if item.get("tracker_id") == tracker_id),
                        None,
                    )
                    fresh = time.monotonic() - self._last_vision_message_at <= 6.0
                if current is None or not fresh:
                    print("[VISION] Host left the camera view while centering.")
                    break
                center_x = float(current.get("center_pixel_x", 0.0))
                bearing = math.atan2(center_x - cx, fx)
                if abs(bearing) <= 0.07:
                    centered = True
                    break
                # Positive image offset is camera-right, which is negative robot yaw.
                turn = max(-0.60, min(0.60, -bearing))
                if not self._spin_by(turn):
                    break
                total_turn += turn
                with self._lock:
                    previous_sequence = self._vision_sequence
                deadline = time.monotonic() + 7.0
                while time.monotonic() < deadline:
                    with self._lock:
                        if self._vision_sequence != previous_sequence:
                            break
                    time.sleep(0.05)
            if centered:
                enrolled = self.enroll_guest_identity(
                    host_id, timeout=timeout, tracker_id=tracker_id
                )
        finally:
            if abs(total_turn) > 0.01:
                with self._lock:
                    before_restore = self._vision_sequence
                if self._spin_by(-total_turn):
                    deadline = time.monotonic() + 7.0
                    while time.monotonic() < deadline:
                        with self._lock:
                            if self._vision_sequence != before_restore:
                                break
                        time.sleep(0.05)
                else:
                    print("[NAV] Warning: unable to restore the initial heading after host enrollment.")

        if not centered:
            print("[VISION] Could not center the host; enrollment skipped.")
            return False
        return enrolled

    def _on_message(self, message):
        try:
            payload = json.loads(message.data)
            people = payload.get("people", [])
            seats = payload.get("seats", [])
            if not isinstance(people, list) or not isinstance(seats, list):
                return
        except (json.JSONDecodeError, TypeError, AttributeError):
            return

        with self._lock:
            self._people = people
            self._seats = seats
            self._last_vision_message_at = time.monotonic()
            self._vision_sequence += 1
        self._received.set()

    def _on_guest_description(self, message):
        try:
            payload = json.loads(message.data)
            guest_id = payload["guest_id"]
        except (json.JSONDecodeError, TypeError, KeyError):
            return
        with self._lock:
            self._guest_descriptions[guest_id] = payload

    def request_guest_description(self, guest_id):
        """Ask the vision node to describe this enrolled guest (cropped); returns immediately."""
        publisher = getattr(self, "_identity_command_publisher", None)
        if self._node is None or publisher is None or not self._wait_subscribed(publisher):
            return False
        from std_msgs.msg import String
        with self._lock:
            self._guest_descriptions.pop(guest_id, None)
        publisher.publish(String(data=json.dumps({"action": "describe_guest", "guest_id": guest_id})))
        return True

    def guest_description(self, guest_id, timeout=0.0):
        """Return {'features': {...}} once ready, or None. Non-blocking with timeout=0."""
        deadline = time.monotonic() + timeout
        while True:
            with self._lock:
                result = getattr(self, "_guest_descriptions", {}).get(guest_id)
            if result is not None or time.monotonic() >= deadline:
                return result
            time.sleep(0.1)

    def _on_people_fast(self, message):
        try:
            payload = json.loads(message.data)
            people = payload.get("people", [])
            width = payload.get("image_width")
        except (json.JSONDecodeError, TypeError, AttributeError):
            return
        with self._lock:
            self._fast_people = people if isinstance(people, list) else []
            self._fast_image_width = width
            self._fast_people_at = time.monotonic()

    def _on_odom(self, message):
        q = message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._odom_yaw, self._odom_at = yaw, time.monotonic()

    def _publish_turn(self, angular_z):
        from geometry_msgs.msg import Twist
        twist = Twist()
        twist.angular.z = float(angular_z)
        self._cmd_vel_publisher.publish(twist)

    def face_guest(self, guest_id, duration=None, stop_event=None, gain=1.2,
                   max_speed=0.6, min_speed=0.30, deadband=0.05, lost_timeout=3.0,
                   on_command=None, fallback_nearest=False, fallback_max_bearing=0.45,
                   start_deg=8.0, track_id=None):
        """Turn in place to keep an enrolled guest centred in the camera.

        ``track_id`` (optional) targets that tracked person first; the guest's
        vision label is used when that track is not in view.

        Runs at 10 Hz until ``stop_event`` is set, ``duration`` seconds pass, or
        the guest is not identified for ``lost_timeout`` seconds. Only rotates
        (angular.z on /cmd_vel); never drives. Do not run while Nav2 is moving
        the robot. Returns True if the guest was centred at least once.
        """
        if self._cmd_vel_publisher is None:
            print("[GAZE] /cmd_vel publisher unavailable; start() the monitor first.")
            return False
        from robo_cup_robot.vision.gaze_control import GazeController
        # Hysteresis (turn when > start_deg off, stop within `deadband`) plus a
        # Kalman-filtered world direction, as in the Help Me Carry follower.
        controller = GazeController(start_deg=start_deg, stop_deg=math.degrees(deadband),
                                    gain=gain, min_speed=min_speed, max_speed=max_speed)
        started = time.monotonic()
        last_seen = started
        centred = False
        try:
            while True:
                now = time.monotonic()
                if stop_event is not None and stop_event.is_set():
                    break
                if duration is not None and now - started >= duration:
                    break
                with self._lock:
                    fresh = now - self._fast_people_at <= 0.5
                    people = list(self._fast_people) if fresh else []
                    width = self._fast_image_width
                    fx, cx = self._camera_fx, self._camera_cx
                matches = []
                if track_id is not None:  # a person picked by match_people_to_guests
                    matches = [p for p in people if p.get("tracker_id") == track_id]
                if not matches:
                    matches = [p for p in people if guest_id is not None and p.get("guest_id") == guest_id]
                if not matches and fallback_nearest and people and width:
                    # Guest not (yet) identified: look at the person nearest the
                    # image centre, but never swing far to someone in the background.
                    centre = cx if cx is not None else width / 2.0
                    nearest = min(people, key=lambda p: abs(float(p.get("center_pixel_x", 0)) - centre))
                    focal = fx or width / (2 * math.tan(math.radians(34.5)))
                    if abs(math.atan2(float(nearest.get("center_pixel_x", 0)) - centre, focal)) <= fallback_max_bearing:
                        matches = [nearest]
                with self._lock:
                    robot_yaw = self._odom_yaw if now - self._odom_at <= 0.5 else None
                bearing = None
                if len(matches) == 1 and width:
                    last_seen = now
                    if cx is None:
                        cx = width / 2.0
                    if fx is None:  # assume a ~69 degree horizontal field of view
                        fx = width / (2 * math.tan(math.radians(34.5)))
                    # Positive image offset is camera-right, which is negative robot yaw.
                    bearing = math.atan2(float(matches[0]["center_pixel_x"]) - cx, fx)
                speed, error = controller.update(now, bearing=bearing, robot_yaw=robot_yaw)
                if bearing is not None:
                    if speed == 0.0:
                        centred = True
                    status = f"bearing {math.degrees(-error if error is not None else bearing):+.1f} deg"
                else:
                    status = "ambiguous" if len(matches) > 1 else "not visible"
                    if now - last_seen > lost_timeout:
                        print(f"[GAZE] Lost {guest_id} for {lost_timeout:.0f}s; stopping.")
                        break
                self._publish_turn(speed)
                if on_command is not None:
                    on_command(speed, status)
                time.sleep(0.1)
        finally:
            for _ in range(3):
                self._publish_turn(0.0)
        return centred

    def _on_description(self, message):
        with self._lock:
            self._description = message.data.strip()
        self._description_received.set()

    def _on_vision_status(self, message):
        try:
            status = json.loads(message.data)
            if not isinstance(status, dict):
                return
        except (json.JSONDecodeError, TypeError):
            return
        with self._lock:
            self._vision_status = status
        self._vision_status_received.set()

    def _on_identity_status(self, message):
        try:
            status = json.loads(message.data)
            if not isinstance(status, dict) or not status.get("guest_id"):
                return
        except (json.JSONDecodeError, TypeError):
            return
        with self._lock:
            self._identity_status[status["guest_id"]] = status
        self._identity_status_received.set()

    def start_enrollment(self, guest_id, timeout=35.0, tracker_id=None):
        """Send an enrollment request without waiting; check it with enrollment_result()."""
        publisher = getattr(self, "_identity_command_publisher", None)
        if self._node is None or publisher is None:
            print("[VISION] ROS identity enrollment is unavailable.")
            return False
        with self._lock:
            self._identity_status.pop(guest_id, None)
        self._identity_status_received.clear()

        from std_msgs.msg import String

        request = String()
        # The node gives up slightly before we do, so its failure reason arrives.
        payload = {"action": "enroll", "guest_id": guest_id, "timeout": max(1.0, timeout - 2.0)}
        if tracker_id is not None:
            payload["tracker_id"] = int(tracker_id)
        request.data = json.dumps(payload)
        if not self._wait_subscribed(publisher):
            print("[VISION] The vision node is not listening for enrollment requests.")
            return False
        publisher.publish(request)
        return True

    def enrollment_result(self, guest_id, timeout=0.0):
        """Return True (enrolled), False (failed) or None (still running) for a started enrollment."""
        deadline = time.monotonic() + timeout
        while True:
            with self._lock:
                status = self._identity_status.get(guest_id)
            if status and status.get("status") == "enrolled":
                print(f"[VISION] Enrolled {guest_id}: {status.get('detail', '')}")
                return True
            if status and status.get("status") == "failed":
                print(f"[VISION] Could not enroll {guest_id}: {status.get('detail', '')}")
                return False
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self._identity_status_received.wait(min(0.5, remaining))
            self._identity_status_received.clear()

    def enroll_guest_identity(self, guest_id, timeout=35.0, tracker_id=None):
        """Request an isolated multi-frame guest enrollment and wait for status."""
        if not self.start_enrollment(guest_id, timeout=timeout, tracker_id=tracker_id):
            return False
        result = self.enrollment_result(guest_id, timeout=timeout)
        if result is None:
            print(f"[VISION] Timed out enrolling {guest_id}.")
            return False
        return result

    @staticmethod
    def _wait_subscribed(publisher, timeout=5.0):
        """A message published before ROS connects to the subscriber is silently lost."""
        deadline = time.monotonic() + timeout
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.05)
        return publisher.get_subscription_count() > 0

    def get_people(self):
        """Return fresh person identities from the latest vision snapshot."""
        with self._lock:
            if time.monotonic() - self._last_vision_message_at > 6.0:
                return None
            return None if self._people is None else list(self._people)

    def get_available_seat(self, timeout=0.0):
        """Return the nearest depth-valid free chair/couch from a fresh snapshot."""
        deadline = time.monotonic() + timeout
        while True:
            with self._lock:
                seats = self._seats
                fresh = time.monotonic() - self._last_vision_message_at <= 6.0
            if seats is not None and fresh:
                available = [
                    seat for seat in seats
                    if seat.get("status", "").lower() == "empty seat"
                    and 0.0 < float(seat.get("distance_meters", 0.0)) <= 5.0
                ]
                if available:
                    return min(
                        available,
                        key=lambda seat: float(seat["distance_meters"]),
                    )
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            time.sleep(min(0.1, remaining))

    def wait_for_seat_occupied(self, seat_id, timeout=20.0):
        """Wait until the selected place is occupied according to pose tracking."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                seats = self._seats
                fresh = time.monotonic() - self._last_vision_message_at <= 6.0
            if fresh and seats is not None:
                seat = next((item for item in seats if item.get("id") == seat_id), None)
                if seat is not None and seat.get("status", "").lower() == "occupied seat":
                    return True
            time.sleep(min(0.1, max(0.0, deadline - time.monotonic())))
        return False

    @staticmethod
    def _overlap_ratio(box, seat_box):
        """Fraction of the seat box covered by a person box."""
        px1, py1, px2, py2 = (float(v) for v in box)
        sx1, sy1, sx2, sy2 = (float(v) for v in seat_box)
        overlap = max(0.0, min(sx2, px2) - max(sx1, px1)) * max(0.0, min(sy2, py2) - max(sy1, py1))
        return overlap / max(1.0, (sx2 - sx1) * (sy2 - sy1))

    @staticmethod
    def _valid_box(box):
        return isinstance(box, (list, tuple)) and len(box) == 4

    def wait_for_guest_sitting(self, guest_id, selected_seat=None, timeout=20.0, confirm_duration=1.0,
                               require_occupied=True):
        """Confirm the enrolled guest is sitting.

        With ``selected_seat`` the guest must overlap that seat; with None, any
        visible chair counts (the rules score offering a free seat, not which
        chair the guest finally picks). Without any visible chair a confident
        sitting pose is enough, since the guest's body can hide the chair.
        With ``require_occupied`` the chair under the guest must also be
        marked occupied by the seat tracker, so the robot only moves on once
        the seat itself agrees the guest has sat down.
        """
        deadline = time.monotonic() + timeout
        sitting_since = None
        last_sequence = -1
        while time.monotonic() < deadline:
            with self._lock:
                people = self._people
                seats = list(self._seats or [])
                fresh = time.monotonic() - self._last_vision_message_at <= 4.0
                sequence = self._vision_sequence

            if fresh and people is not None and sequence != last_sequence:
                last_sequence = sequence
                candidates = seats
                if selected_seat is not None and self._valid_box(selected_seat.get("bbox")):
                    candidates = [selected_seat]
                    if require_occupied:  # use the latest status of that same chair
                        candidates = [s for s in seats if s.get("id") == selected_seat.get("id")] or []
                if require_occupied:
                    candidates = [s for s in candidates if s.get("status", "").lower() == "occupied seat"]
                seat_boxes = [seat["bbox"] for seat in candidates if self._valid_box(seat.get("bbox"))]
                if require_occupied and not seat_boxes:
                    sitting_since = None
                    time.sleep(0.05)
                    continue
                guest_is_sitting = False
                for person in people:
                    box = person.get("bbox")
                    if (
                        not self._valid_box(box)
                        or person.get("guest_id") != guest_id
                        or person.get("identity_state") not in ("TRACKING", "REID_RECOVERED")
                        or person.get("posture") != "sitting"
                        or float(person.get("pose_confidence", 0.0)) < 0.35
                    ):
                        continue
                    if not seat_boxes or any(self._overlap_ratio(box, seat) >= 0.15 for seat in seat_boxes):
                        guest_is_sitting = True
                        break
                if guest_is_sitting:
                    if sitting_since is None:
                        sitting_since = time.monotonic()
                    elif time.monotonic() - sitting_since >= confirm_duration:
                        return True
                else:
                    sitting_since = None

            time.sleep(0.05)
        return False

    def start_gaze(self, guest_id):
        """Keep looking at the guest (or the person in front) in the background.

        Used while talking, so the robot follows a guest who steps side to side.
        Call stop_gaze() before any navigation: both send /cmd_vel.
        """
        self.stop_gaze()
        stop = threading.Event()
        thread = threading.Thread(
            target=self.face_guest, args=(guest_id,),
            kwargs={"stop_event": stop, "lost_timeout": float("inf"), "fallback_nearest": True},
            daemon=True)
        self._gaze = (stop, thread)
        thread.start()

    def stop_gaze(self):
        gaze = getattr(self, "_gaze", None)
        if gaze is not None:
            gaze[0].set()
            gaze[1].join(timeout=2.0)
            self._gaze = None

    def match_people_to_guests(self, guest_ids, duration=2.0, label_bonus=0.10, min_score=0.35):
        """Decide which visible person is which guest by comparing them jointly.

        Collects each person's similarity to every guest for ``duration``
        seconds and picks the one-to-one pairing with the best total score, so
        two seated guests who swapped places are still told apart even when
        neither passes the usual yes/no threshold. A person vision already
        labels as a guest gets a small bonus for that guest; a person scoring
        below ``min_score`` for a guest (clearly someone else, e.g. the host)
        is never paired with that guest. Returns
        {guest_id: tracker_id} for the guests it could place.
        """
        import itertools

        guest_ids = [g for g in guest_ids if g]
        totals, counts, labels = {}, {}, {}
        deadline = time.monotonic() + duration
        last_batch = None
        while time.monotonic() < deadline:
            with self._lock:
                people = self._fast_people
            if people is not last_batch:
                last_batch = people
                for person in people or []:
                    track = person.get("tracker_id")
                    scores = person.get("guest_scores") or {}
                    if track is None or not scores:
                        continue
                    counts[track] = counts.get(track, 0) + 1
                    for guest in guest_ids:
                        if guest in scores:
                            totals.setdefault(track, {}).setdefault(guest, []).append(float(scores[guest]))
                    if person.get("guest_id") in guest_ids:
                        labels[track] = person["guest_id"]
            time.sleep(0.05)

        tracks = [t for t in totals if counts.get(t, 0) >= 2]
        mean = {
            (t, g): sum(v) / len(v) + (label_bonus if labels.get(t) == g else 0.0)
            for t in tracks for g, v in totals[t].items()
            if sum(v) / len(v) >= min_score
        }
        best, best_total = {}, None
        # Place as many guests as possible; among those pairings, the best total.
        for size in range(min(len(guest_ids), len(tracks)), 0, -1):
            for chosen_guests in itertools.permutations(guest_ids, size):
                for chosen_tracks in itertools.permutations(tracks, size):
                    pairs = list(zip(chosen_guests, chosen_tracks))
                    if any((t, g) not in mean for g, t in pairs):
                        continue
                    total = sum(mean[(t, g)] for g, t in pairs)
                    if best_total is None or total > best_total:
                        best_total, best = total, {g: t for g, t in pairs}
            if best:
                break
        print("[MATCH] people vs guests: " + "; ".join(
            f"track {t} " + ", ".join(f"{g}={mean[(t, g)]:.2f}" for g in guest_ids if (t, g) in mean)
            + (f" (labelled {labels[t]})" if t in labels else "")
            for t in tracks) + f" -> {best}")
        return best

    def face_guest_once(self, guest_id, timeout=10.0, settle_s=0.6, track_id=None, start_deg=8.0):
        """Turn until the guest is centred and stays centred briefly, then stop.

        start_deg: only turn when the guest is more than this far off centre. The
        introductions pass a small value (2 Dec): two seated neighbours are only
        ~10 deg apart, so with 8 deg the robot often did not turn between them.
        """
        done = threading.Event()
        centred_since = [None]

        def on_command(speed, status):
            if speed == 0.0 and status.startswith("bearing"):
                if centred_since[0] is None:
                    centred_since[0] = time.monotonic()
                elif time.monotonic() - centred_since[0] >= settle_s:
                    done.set()
            else:
                centred_since[0] = None

        return self.face_guest(guest_id, duration=timeout, stop_event=done, on_command=on_command,
                               track_id=track_id, start_deg=start_deg)

    def guest_blocking_seats(self, guest_id):
        """True when this guest stands in front of a chair (hiding it from the camera)."""
        with self._lock:
            people = list(self._people or [])
            seats = list(self._seats or [])
        for person in people:
            box = person.get("bbox")
            if person.get("guest_id") != guest_id or person.get("posture") == "sitting" or not self._valid_box(box):
                continue
            if any(self._valid_box(seat.get("bbox")) and self._overlap_ratio(box, seat["bbox"]) >= 0.30
                   for seat in seats):
                return True
            # Standing close in the middle of the view also hides chairs behind.
            distance = float(person.get("distance_meters") or 0.0)
            if 0.0 < distance < 1.5:
                return True
        return False

    def _wait_new_vision(self, messages=2, timeout=10.0):
        """Wait for vision messages produced after now (e.g. after the robot turned)."""
        with self._lock:
            start = self._vision_sequence
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if self._vision_sequence - start >= messages:
                    return True
            time.sleep(0.05)
        return False

    def seat_bearing(self, seat):
        """Robot yaw change (rad, + = left) that would centre this seat in the camera."""
        with self._lock:
            fx, cx = self._camera_fx, self._camera_cx
        width = float(seat.get("image_width", 640))
        if cx is None:
            cx = width / 2.0
        if fx is None:
            fx = width / (2 * math.tan(math.radians(34.5)))
        # Positive image offset is camera-right, which is negative robot yaw.
        return -math.atan2(float(seat.get("center_pixel_x", cx)) - cx, fx)

    def face_seat(self, seat, tolerance=0.06):
        """Turn in place toward a seat (the robot's way of pointing at it).

        Returns the free seat now nearest the image centre, or None when the
        view after turning has no free seat (the caller can still say "in
        front of me", since the robot now faces where the seat was).
        """
        turn = self.seat_bearing(seat)
        if abs(turn) > tolerance and not self._spin_by(turn):
            print("[SEAT] Could not turn toward the seat.")
            return None
        if abs(turn) > tolerance:
            self._wait_new_vision(messages=2)
        with self._lock:
            seats = list(self._seats or [])
        free = [s for s in seats if s.get("status", "").lower() == "empty seat"
                and 0.0 < float(s.get("distance_meters", 0.0)) <= 5.0]
        if not free:
            return None
        return min(free, key=lambda s: abs(self.seat_bearing(s)))

    def scan_for_seat(self, step=0.6, settle_messages=2):
        """Look left, then right, for a free seat when none is visible ahead.

        Leaves the robot facing the view where a seat was found; otherwise
        turns back to the original heading. Returns the seat or None.
        """
        turned = 0.0
        for turn in (step, -2 * step):
            if not self._spin_by(turn):
                break
            turned += turn
            self._wait_new_vision(messages=settle_messages)
            seat = self.get_available_seat(timeout=2.0)
            if seat is not None:
                return seat
        if abs(turned) > 0.01:
            self._spin_by(-turned)  # back to the start heading
        return None

    def wait_for_guest_identities(self, guest_ids, timeout=20.0):
        """Require each logical guest to be visibly and uniquely identified."""
        required = set(guest_ids)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            people = self.get_people()
            if people is not None:
                matches = {}
                for person in people:
                    guest_id = person.get("guest_id")
                    if guest_id in required and person.get("identity_state") in (
                        "TRACKING", "REID_RECOVERED"
                    ):
                        matches.setdefault(guest_id, []).append(person)
                if all(len(matches.get(guest_id, [])) == 1 for guest_id in required):
                    return matches
            time.sleep(min(0.1, max(0.0, deadline - time.monotonic())))
        return None

    def describe_scene(self, timeout=30.0):
        """Ask the vision node to describe its latest frame and await its reply."""
        if self._node is None or not hasattr(self, "_describe_publisher"):
            return None
        with self._lock:
            self._description = None
        self._description_received.clear()

        from std_msgs.msg import String

        request = String()
        request.data = "describe_latest_frame"
        if not self._wait_subscribed(self._describe_publisher):
            return None
        self._describe_publisher.publish(request)
        if not self._description_received.wait(timeout):
            return None
        with self._lock:
            return self._description

    def face(self, expression=None, event=None):
        """FACE (1 Dec, additive): fire-and-forget; the task never waits for the face."""
        try:
            if event:
                self.face_task_event_pub.publish(self._face_string(data=event))
            if expression:
                self.face_expression_pub.publish(self._face_string(data=expression))
        except Exception:
            pass

    def stop(self):
        """Stop this subscriber without shutting down another ROS context."""
        if self._executor is not None:
            self._executor.shutdown()
        if self._node is not None:
            self._node.destroy_node()
        if self._thread is not None:
            self._thread.join(timeout=1.0)

