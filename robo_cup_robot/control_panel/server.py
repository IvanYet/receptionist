"""Receptionist control panel: a local web page (http://127.0.0.1:8090) for the robot.

Run: start / end everything, STOP, live status and logs, door trigger, robot position.
Map & locations: mapping with driving from the page, map editor, active map,
save and test door/table/seats/start locations, full rehearsal drive.
Mic: level meter, voice check, speech test, mic settings.  Review: host details,
run summary, YOLO captures.  Started by run_panel.sh.

Additive tool (2 Dec): it starts and stops the same commands used from the terminal.
Files it may write: speech_config.py (mic settings), task_manager/door_trigger.json,
task_1/host.json, maps/<map>.locations.json and map files it saves or edits
(old versions are copied to control_panel/backups first). Delete this folder to remove it.
"""

import ast
import base64
import collections
import io
import json
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
import wave
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

PANEL = Path(__file__).resolve().parent
REPO = PANEL.parents[1]                       # ~/Desktop/receptionist
NAV = REPO / "robo_cup_robot" / "navigation"
MAIN_PY = REPO / "robo_cup_robot" / "task_manager" / "main.py"
SPEECH_CONFIG = REPO / "robo_cup_robot" / "speech" / "speech_config.py"
HOST_FILE = REPO / "robo_cup_robot" / "task_1" / "host.json"
DOOR_TRIGGER = REPO / "robo_cup_robot" / "task_manager" / "door_trigger.json"
MAPS_DIR = NAV / "src" / "my_esp_driver" / "maps"
ACTIVE_MAP_FILE = PANEL / "active_map.json"
LOGS, RECORDINGS, BACKUPS = PANEL / "logs", PANEL / "recordings", PANEL / "backups"
LIDAR_PORT = ("/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_"
              "56762bd8f2fced118c5dacfbf8a91825-if00-port0")
CAPTURE_DIR = Path.home() / "Desktop" / f"receptionist_yolo_captures_{time.strftime('%Y-%m-%d')}"
HOST, PORT = "127.0.0.1", 8090
LOCATION_NAMES = ("start", "door", "table", "seats")
SAVE_MIN_FIT = 35          # % scan-to-map fit needed to save a location (unless forced)
TELEOP_MAX = (0.20, 0.6)   # m/s, rad/s for driving from the page
for folder in (LOGS, RECORDINGS, BACKUPS):
    folder.mkdir(exist_ok=True)

DOOR_FIELDS = {  # name: (min, max, label)
    "min_distance_m": (0.2, 5.0, "Closest distance (m)"),
    "max_distance_m": (0.3, 6.0, "Farthest distance (m)"),
    "hold_s": (0.2, 15.0, "Must stay this long (s)"),
    "center_fraction": (0.1, 1.0, "Width of 'in front' (share of camera view)"),
    "gap_s": (0.0, 3.0, "Detection gaps forgiven (s)"),
}
# Anything matching these is part of the robot stack and is stopped by "End everything",
# also when it was started from a terminal instead of this panel.
STACK_PATTERNS = (
    "task_manager.main", "weiheng_face_bridge", "face_on_mini.py", "receptionist_vision_node",
    "navigation.launch.py", "component_container", "rviz2", "rs_launch.py", "realsense2_camera",
    "robot.launch.py", "sllidar_node", "lidar_filter", "ekf_node", "robot_state_publisher",
    "joint_state_publisher", "esp_bridge", "wheels_loop.sh", "panel_speech_test.py", "speech_test.py",
    "slam_toolbox", "teleop_twist", "map_saver",
)
LOG_NOISE = re.compile(r"RTPS|ALSA lib|alsa|jack server|weiheng_yellow_face_display\]|QFontDatabase|"
                       r"Qt no longer|Numeric mode|TIMING\] (Noise|Audio normalization|Write audio)")


def log(message):
    line = f"{time.strftime('%H:%M:%S')} {message}"
    print(line, flush=True)
    with open(LOGS / "panel.log", "a", encoding="utf-8") as handle:
        handle.write(line + "\n")


def backup(path):
    if path.exists():
        target = BACKUPS / f"{path.stem}_{time.strftime('%Y%m%d_%H%M%S')}{path.suffix}"
        target.write_bytes(path.read_bytes())
        return target
    return None


# ---------------------------------------------------------------- maps and locations
def list_maps():
    return sorted(p.stem for p in MAPS_DIR.glob("*.yaml") if not p.stem.endswith("_raw"))


def active_map():
    try:
        name = json.loads(ACTIVE_MAP_FILE.read_text())["map"]
        if (MAPS_DIR / f"{name}.yaml").exists():
            return name
    except (OSError, ValueError, KeyError):
        pass
    return "receptionist_map_v5"


def set_active_map(name):
    if name not in list_maps():
        raise ValueError(f"no map called {name}")
    ACTIVE_MAP_FILE.write_text(json.dumps({"map": name}) + "\n")
    log(f"active map set to {name} (used from the next Start)")


def map_yaml(name=None):
    return MAPS_DIR / f"{name or active_map()}.yaml"


def read_locations(name=None):
    """Locations of a map; for the active map without a file, the values in main.py."""
    name = name or active_map()
    path = MAPS_DIR / f"{name}.locations.json"
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        pass
    if name != "receptionist_map_v5":
        return {}
    poses = {}
    text = MAIN_PY.read_text(encoding="utf-8")
    for label, const in (("door", "DOOR_POSE"), ("table", "TABLE_POSE"), ("seats", "SEATING_AREA_POSE")):
        match = re.search(rf"^{const} = (\{{[^}}]*\}})", text, re.MULTILINE)
        if match:
            poses[label] = ast.literal_eval(match.group(1))
    return poses


def write_location(label, pose):
    if label not in LOCATION_NAMES:
        raise ValueError(f"unknown location {label}")
    path = MAPS_DIR / f"{active_map()}.locations.json"
    locations = read_locations()
    backup(path)
    locations[label] = {k: round(float(pose[k]), 4) for k in ("x", "y", "yaw")}
    path.write_text(json.dumps(locations, indent=2) + "\n", encoding="utf-8")
    log(f"saved location {label} = {locations[label]} on {active_map()}")


def load_map_image(name):
    """(grey image array, resolution, origin x, origin y) of a saved map."""
    import numpy as np
    import yaml
    from PIL import Image
    meta = yaml.safe_load(map_yaml(name).read_text())
    image_path = Path(meta["image"])
    if not image_path.is_absolute():
        image_path = map_yaml(name).parent / image_path
    return np.array(Image.open(image_path).convert("L")), meta["resolution"], meta["origin"][0], meta["origin"][1]


# ---------------------------------------------------------------- processes
def base_cmd():
    return (f"{shlex.quote(str(PANEL / 'wheels_loop.sh'))} > {shlex.quote(str(LOGS / 'wheels.log'))} 2>&1 & "
            f"ros2 launch my_robot_bringup robot.launch.py serial_port:={LIDAR_PORT}")


NVIDIA = "__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia"


def plan(mode):
    """[(name, seconds after start, command)] for a mode, using the active map."""
    yaml_path = shlex.quote(str(map_yaml()))
    repo, capture = shlex.quote(str(REPO)), shlex.quote(str(CAPTURE_DIR))
    camera = ("camera", 0, "ros2 launch realsense2_camera rs_launch.py enable_color:=true enable_depth:=true "
                           "align_depth.enable:=true depth_module.depth_profile:=640x480x30 "
                           "rgb_camera.color_profile:=640x480x30")
    nav2 = ("nav2", 4, f"{NVIDIA} ros2 launch my_esp_driver navigation.launch.py map:={yaml_path}")
    vision = ("vision", 4, f"cd {repo} && RECEPTIONIST_CAPTURE_DIR={capture} RECEPTIONIST_VLM=1 "
                           ".vision-venv/bin/python -u -m robo_cup_robot.vision.receptionist_vision_node")
    task = ("task", 25, f"cd {repo} && RECEPTIONIST_CAPTURE_DIR={capture} RECEPTIONIST_MAP={yaml_path} "
                        ".robot-venv/bin/python -u -m robo_cup_robot.task_manager.main")
    slam = ("slam", 4, "ros2 launch slam_toolbox online_async_launch.py "
                       "slam_params_file:=src/my_esp_driver/config/mapper_params_online_async.yaml use_sim_time:=false")
    rviz = ("rviz", 6, f"{NVIDIA} rviz2 -d src/my_esp_driver/config/lidar.rviz")
    base = ("base", 0, base_cmd())
    return {"task": [base, camera, nav2, vision, task],
            "nav": [base, nav2],
            "mapping": [base, slam, rviz]}[mode]


MODE_LABELS = {"task": "everything", "nav": "navigation only", "mapping": "mapping"}


class Stack:
    OUTSIDE = {  # how to spot each part when it was started from a terminal
        "base": ("sllidar_node", "esp_bridge", "robot.launch.py"),
        "camera": ("realsense2_camera",),
        "nav2": ("navigation.launch.py",),
        "vision": ("receptionist_vision_node",),
        "task": ("task_manager.main",),
        "slam": ("slam_toolbox",),
        "rviz": ("rviz2",),
    }

    def __init__(self):
        self.procs = {}          # name -> Popen
        self.phase = "idle"      # idle / starting / running / stopping
        self.mode = None
        self.lock = threading.Lock()
        self.cancel_start = threading.Event()
        self.extra = {}          # tools (speech test)

    def _spawn(self, name, command):
        logfile = open(LOGS / f"{name}.log", "w", encoding="utf-8")
        logfile.write(f"$ {command}\n")
        logfile.flush()
        proc = subprocess.Popen(
            [str(NAV / "ros.sh"), "bash", "-c", command], cwd=str(NAV),
            stdout=logfile, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
            start_new_session=True,
        )
        log(f"started {name} (pid {proc.pid})")
        return proc

    def start(self, mode):
        with self.lock:
            if self.phase in ("starting", "stopping"):
                return False
            self.phase, self.mode = "starting", mode
        threading.Thread(target=self._start_sequence, args=(mode,), daemon=True).start()
        return True

    def _start_sequence(self, mode):
        log(f"START {MODE_LABELS[mode].upper()} on map {active_map()}: stopping everything first (fresh launch)")
        self.cancel_start.clear()
        self._stop_sequence(final_phase="starting")
        self.mode = mode
        started = time.monotonic()
        CAPTURE_DIR.mkdir(parents=True, exist_ok=True)
        for name, delay, command in plan(mode):
            while time.monotonic() - started < delay:
                if self.cancel_start.wait(0.2):
                    log("start cancelled")
                    return
            self.procs[name] = self._spawn(name, command)
        self.phase = "running"
        log("all parts started")

    def stop_all(self):
        with self.lock:
            if self.phase == "stopping":
                return False
            self.phase = "stopping"
        self.cancel_start.set()
        threading.Thread(target=self._stop_sequence, daemon=True).start()
        return True

    def _signal_group(self, proc, sig):
        try:
            os.killpg(proc.pid, sig)
        except (ProcessLookupError, PermissionError):
            pass

    def stop_task_only(self):
        task = self.procs.get("task")
        if task and task.poll() is None:
            self._signal_group(task, signal.SIGINT)
            return True
        outside = find_stack_pids(("task_manager.main",))
        for pid in outside:
            try:
                os.kill(pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        return bool(outside)

    def _stop_sequence(self, final_phase="idle"):
        log("END EVERYTHING: task first (face gets its cancel), then the rest")
        self.phase = "stopping" if final_phase == "idle" else final_phase
        ROBOT.cancel_job("stopping everything")
        # The wheel auto-restart loop would bring esp_bridge back while we stop it.
        for pid in find_stack_pids(("wheels_loop.sh",)):
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        order = ["task", "vision", "rviz", "slam", "nav2", "camera", "base"]
        tools = list(self.extra.values())
        for proc in tools:
            self._signal_group(proc, signal.SIGINT)
        task = self.procs.get("task")
        if task and task.poll() is None:
            self._signal_group(task, signal.SIGINT)
            _wait([task], 6.0)
        live = [self.procs[n] for n in order if n in self.procs and self.procs[n].poll() is None]
        for proc in live:
            self._signal_group(proc, signal.SIGINT)
        _wait(live + tools, 6.0)
        for proc in live + tools:
            if proc.poll() is None:
                self._signal_group(proc, signal.SIGTERM)
        _wait(live + tools, 3.0)
        for proc in live + tools:
            if proc.poll() is None:
                self._signal_group(proc, signal.SIGKILL)
        leftovers = sweep_stack()
        if leftovers:
            log(f"stopped leftovers started outside the panel: {leftovers}")
        subprocess.run([str(NAV / "ros.sh"), "ros2", "daemon", "stop"], cwd=str(NAV),
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20)
        sweep_stack(("ros2cli.daemon",))
        still = find_stack_pids()
        log("everything stopped" if not still else f"STILL RUNNING: {still}")
        self.procs, self.extra = {}, {}
        if final_phase == "idle":
            self.phase, self.mode = "idle", None

    def status(self):
        names = [n for n, _, _ in plan(self.mode)] if self.mode else ["base", "camera", "nav2", "vision", "task"]
        outside = find_stack_pids()
        result = {}
        for name in list(dict.fromkeys(names + list(self.procs))):
            proc = self.procs.get(name)
            if proc is None:
                elsewhere = any(p in cmd for cmd in outside.values() for p in self.OUTSIDE.get(name, ()))
                result[name] = "running (terminal)" if elsewhere else "stopped"
            elif proc.poll() is None:
                result[name] = "running"
            else:
                result[name] = f"exited ({proc.returncode})"
        return result

    def mapping_running(self):
        return any("slam_toolbox" in cmd for cmd in find_stack_pids(("slam_toolbox",)).values())


def _wait(procs, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and any(p.poll() is None for p in procs):
        time.sleep(0.2)


def _own_pids():
    pids, pid = set(), os.getpid()
    while pid > 1:
        pids.add(pid)
        try:
            pid = int(Path(f"/proc/{pid}/stat").read_text().split(") ")[1].split()[1])
        except (OSError, IndexError, ValueError):
            break
    return pids


def find_stack_pids(patterns=STACK_PATTERNS):
    """{pid: short cmdline} of robot processes, never this panel or its parents."""
    own, found = _own_pids(), {}
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit() or int(entry.name) in own:
            continue
        try:
            cmd = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="ignore").strip()
        except OSError:
            continue
        if cmd and "control_panel/server.py" not in cmd and any(p in cmd for p in patterns):
            found[int(entry.name)] = cmd[:90]
    return found


def sweep_stack(patterns=STACK_PATTERNS):
    found = find_stack_pids(patterns)
    for sig, wait in ((signal.SIGINT, 3.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
        for pid in list(found):
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline and any(Path(f"/proc/{p}").exists() for p in found):
            time.sleep(0.2)
        found = {p: c for p, c in found.items() if Path(f"/proc/{p}").exists()}
        if not found:
            break
    return list(find_stack_pids(patterns).values()) if found else []


def task_state(stack):
    """What the task is doing, read from its log."""
    proc = stack.procs.get("task")
    if proc is None:
        return "running (terminal)" if find_stack_pids(("task_manager.main",)) else "not started"
    if proc.poll() is not None:
        return f"exited ({proc.returncode})"
    try:
        text = (LOGS / "task.log").read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return "starting"
    ready, woke = text.rfind("Say 'Hey Jarvis'"), text.rfind("Wait for wake word:")
    if ready == -1:
        return "starting"
    if woke < ready:
        return "READY - say 'Hey Jarvis' or press Start task"
    door_wait = text.rfind("[DOOR] Waiting for guest")
    if door_wait > max(text.rfind("[DOOR] Guest"), text.rfind("[DOOR] 'Guest is here'"),
                       text.rfind("[DOOR] Door trigger switched off")):
        return "waiting at the door for a guest"
    return "running a guest round"


def read_door_trigger():
    try:
        return json.loads(DOOR_TRIGGER.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {"enabled": True, "min_distance_m": 0.5, "max_distance_m": 1.8, "hold_s": 2.0,
                "center_fraction": 0.6, "gap_s": 0.5}


def write_door_trigger(changes):
    settings = read_door_trigger()
    for name, value in changes.items():
        if name == "enabled":
            settings["enabled"] = bool(value)
            continue
        if name not in DOOR_FIELDS:
            raise ValueError(f"unknown setting {name}")
        low, high, label = DOOR_FIELDS[name]
        value = float(value)
        if not low <= value <= high:
            raise ValueError(f"{label} must be between {low} and {high}")
        settings[name] = value
    if settings["min_distance_m"] >= settings["max_distance_m"]:
        raise ValueError("closest distance must be smaller than farthest distance")
    DOOR_TRIGGER.write_text(json.dumps(settings, indent=2) + "\n", encoding="utf-8")
    log(f"door trigger saved: {settings} (the task uses it straight away)")


# ---------------------------------------------------------------- ROS side
class Robot:
    """ROS node: rates, pose, scan fit, live map, door readout, driving, goals, STOP."""

    TOPICS = ("scan", "odom", "camera", "people")

    def __init__(self):
        self.stamps = {name: collections.deque(maxlen=200) for name in self.TOPICS}
        self.pose = None              # from /amcl_pose
        self.fit = None
        self.last_scan = None
        self.people, self.people_at, self.image_width = [], 0.0, 640
        self.door = {"in_range_since": None, "last_seen": None}
        self.live_map = None          # (grey array, res, ox, oy) from /map while mapping
        self.map_cache = {}           # name -> (mtime, image, res, ox, oy, dist)
        self.teleop = (0.0, 0.0, 0.0)  # lin, ang, monotonic time
        self.job = {"name": None, "running": False, "legs": [], "message": ""}
        self.job_cancel = threading.Event()
        self.ready = False
        self.error = ""
        threading.Thread(target=self._run, daemon=True).start()

    # ---- setup
    def _run(self):
        try:
            import rclpy
            from action_msgs.srv import CancelGoal
            from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
            from nav2_msgs.action import NavigateToPose, Spin
            from nav_msgs.msg import OccupancyGrid, Odometry
            from rclpy.action import ActionClient
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
            from sensor_msgs.msg import CameraInfo, LaserScan
            from std_msgs.msg import String
            from tf2_ros import Buffer, TransformListener

            rclpy.init()
            self.rclpy = rclpy
            self.node = rclpy.create_node("receptionist_control_panel")
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.node.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
            self.node.create_subscription(Odometry, "/odom", lambda _m: self.stamps["odom"].append(time.monotonic()), 20)
            self.node.create_subscription(CameraInfo, "/camera/camera/color/camera_info",
                                          lambda _m: self.stamps["camera"].append(time.monotonic()),
                                          qos_profile_sensor_data)
            self.node.create_subscription(String, "/robot/vision/people_fast", self._on_people_fast, 10)
            self.node.create_subscription(String, "/robot/vision/receptionist_data", self._on_people, 10)
            self.node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_pose, latched)
            self.node.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
            self.pose_pub = self.node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
            self.command_pub = self.node.create_publisher(String, "/robot/task/command", 10)
            self.cmd_vel_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
            self.nav_client = ActionClient(self.node, NavigateToPose, "/navigate_to_pose")
            self.spin_client = ActionClient(self.node, Spin, "/spin")
            self.cancel_clients = [self.node.create_client(CancelGoal, f"/{name}/_action/cancel_goal")
                                   for name in ("navigate_to_pose", "spin", "backup", "drive_on_heading",
                                                "wait", "follow_path", "navigate_through_poses")]
            self.tf = Buffer()
            self._tf_listener = TransformListener(self.tf, self.node)
            self.ready = True
            threading.Thread(target=self._fit_loop, daemon=True).start()
            threading.Thread(target=self._teleop_loop, daemon=True).start()
            rclpy.spin(self.node)
        except Exception as exc:  # the page still works without ROS
            self.error = f"ROS status unavailable: {exc}"
            log(self.error)

    # ---- callbacks
    def _on_scan(self, msg):
        self.stamps["scan"].append(time.monotonic())
        self.last_scan = msg

    def _on_people_fast(self, msg):
        self.stamps["people"].append(time.monotonic())
        try:
            self.image_width = json.loads(msg.data).get("image_width") or self.image_width
        except (ValueError, AttributeError):
            pass

    def _on_people(self, msg):
        try:
            self.people = json.loads(msg.data).get("people", []) or []
            self.people_at = time.monotonic()
        except (ValueError, AttributeError):
            pass

    def _on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = {"x": round(p.x, 2), "y": round(p.y, 2), "yaw_deg": round(math.degrees(yaw), 1)}

    def _on_map(self, msg):
        import numpy as np
        data = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        grey = np.full(data.shape, 205, dtype=np.uint8)
        grey[data == 0] = 254
        grey[data >= 65] = 0
        grey[(data > 0) & (data < 65)] = 205
        o = msg.info.origin.position
        self.live_map = (grey[::-1].copy(), msg.info.resolution, o.x, o.y, time.monotonic())

    # ---- pose and fit
    def robot_pose(self):
        """Live map pose of the robot from TF, or None."""
        if not self.ready:
            return None
        try:
            t = self.tf.lookup_transform("map", "base_footprint", self.rclpy.time.Time()).transform
        except Exception:
            return None
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return {"x": t.translation.x, "y": t.translation.y, "yaw": yaw}

    def _static_map(self, name):
        import numpy as np
        from scipy.ndimage import distance_transform_edt
        path = map_yaml(name)
        mtime = path.stat().st_mtime + (path.with_suffix(".pgm").stat().st_mtime if path.with_suffix(".pgm").exists() else 0)
        cached = self.map_cache.get(name)
        if cached and cached[0] == mtime:
            return cached[1:]
        image, res, ox, oy = load_map_image(name)
        dist = distance_transform_edt(~(image < 100)) * res
        self.map_cache[name] = (mtime, image, res, ox, oy, dist)
        return image, res, ox, oy, dist

    def _fit_loop(self):
        """Every 3 s: share of LiDAR points within 10 cm of a map wall (good pose ~45%+)."""
        import numpy as np
        while True:
            time.sleep(3.0)
            scan = self.last_scan
            if scan is None or not self.stamps["scan"] or time.monotonic() - self.stamps["scan"][-1] > 2.0 \
                    or STACK.mapping_running():
                self.fit = None
                continue
            try:
                _, res, ox, oy, dist = self._static_map(active_map())
                t = self.tf.lookup_transform("map", scan.header.frame_id, self.rclpy.time.Time()).transform
            except Exception:
                self.fit = None
                continue
            q = t.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            r = np.array(scan.ranges)
            a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
            ok = np.isfinite(r) & (r > 0.4) & (r < 8.0)
            if ok.sum() < 30:
                continue
            x = t.translation.x + r[ok] * np.cos(a[ok] + yaw)
            y = t.translation.y + r[ok] * np.sin(a[ok] + yaw)
            h, w = dist.shape
            col = ((x - ox) / res).astype(int)
            row = (h - 1 - ((y - oy) / res)).astype(int)
            inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)
            d = np.where(inside, dist[row.clip(0, h - 1), col.clip(0, w - 1)], 9.0)
            self.fit = round(float(np.mean(d < 0.10)) * 100)

    def rates(self):
        now = time.monotonic()
        return {n: round(sum(1 for s in d if now - s < 2.0) / 2.0, 1) for n, d in self.stamps.items()}

    def set_pose(self, x, y, yaw):
        if not self.ready:
            return False
        from geometry_msgs.msg import PoseWithCovarianceStamped
        for _ in range(2):
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            cov = [0.0] * 36
            cov[0] = cov[7] = 0.06
            cov[35] = 0.03
            msg.pose.covariance = cov
            self.pose_pub.publish(msg)
            time.sleep(0.5)
        log(f"set pose x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.0f} deg")
        return True

    # ---- door readout (same rule as the task's door wait)
    def door_readout(self):
        settings = read_door_trigger()
        now = time.monotonic()
        width = self.image_width or 640
        low = width * (1 - settings["center_fraction"]) / 2
        high = width * (1 + settings["center_fraction"]) / 2
        distances = [
            float(p["distance_meters"]) for p in (self.people if now - self.people_at < 1.0 else [])
            if isinstance(p.get("distance_meters"), (int, float)) and p["distance_meters"] > 0
            and p.get("center_pixel_x") is not None and low <= p["center_pixel_x"] <= high
            and p.get("posture") != "sitting"
        ]
        nearest = min(distances) if distances else None
        state = self.door
        if nearest is not None and settings["min_distance_m"] <= nearest <= settings["max_distance_m"]:
            state["last_seen"] = now
            state["in_range_since"] = state["in_range_since"] or now
        elif state["in_range_since"] and now - state["last_seen"] > settings["gap_s"]:
            state["in_range_since"] = None
        held = now - state["in_range_since"] if state["in_range_since"] else 0.0
        return {"nearest_m": nearest, "in_range": state["in_range_since"] is not None,
                "held_s": round(held, 1), "settings": settings, "fields": DOOR_FIELDS,
                "would_trigger": held >= settings["hold_s"]}

    def send_command(self, command):
        if not self.ready:
            return False
        from std_msgs.msg import String
        self.command_pub.publish(String(data=command))
        log(f"sent task command: {command}")
        return True

    # ---- driving from the page
    def drive(self, lin, ang):
        lin = max(-TELEOP_MAX[0], min(TELEOP_MAX[0], float(lin)))
        ang = max(-TELEOP_MAX[1], min(TELEOP_MAX[1], float(ang)))
        self.teleop = (lin, ang, time.monotonic())

    def _publish_twist(self, lin, ang):
        from geometry_msgs.msg import Twist
        msg = Twist()
        msg.linear.x, msg.angular.z = float(lin), float(ang)
        self.cmd_vel_pub.publish(msg)

    def _teleop_loop(self):
        """20 Hz while the page holds a drive button; stops by itself 0.4 s after the last command."""
        active = False
        while True:
            time.sleep(0.05)
            lin, ang, at = self.teleop
            fresh = time.monotonic() - at < 0.4 and (lin or ang)
            if fresh:
                self._publish_twist(lin, ang)
                active = True
            elif active:
                for _ in range(3):
                    self._publish_twist(0.0, 0.0)
                active = False

    # ---- STOP
    def stop_motion(self):
        """Cancel every Nav2 goal, stop driving from the page, and send zero speed for 1 s."""
        self.teleop = (0.0, 0.0, 0.0)
        self.cancel_job("STOP pressed")
        if self.ready:
            from action_msgs.srv import CancelGoal
            for client in self.cancel_clients:
                if client.service_is_ready():
                    client.call_async(CancelGoal.Request())
            for _ in range(20):
                self._publish_twist(0.0, 0.0)
                time.sleep(0.05)
        log("STOP: goals cancelled, zero speed sent")

    # ---- test drives
    def cancel_job(self, reason):
        if self.job.get("running"):
            self.job_cancel.set()
            self.job["message"] = reason

    def start_job(self, name, stops):
        if self.job.get("running"):
            raise ValueError("a test drive is already running")
        if not self.ready or not self.nav_client.wait_for_server(timeout_sec=2.0):
            raise ValueError("Nav2 is not running: press Start everything or Start navigation only")
        if task_state(STACK) in ("running a guest round", "waiting at the door for a guest"):
            raise ValueError("the task is in a guest round; wait for it to finish or press STOP")
        locations = read_locations()
        missing = [s for s in stops if s not in locations]
        if missing:
            raise ValueError(f"no saved location for {', '.join(missing)}")
        self.job_cancel.clear()
        self.job = {"name": name, "running": True, "message": "",
                    "legs": [{"to": s, "status": "waiting", "seconds": None} for s in stops]}
        threading.Thread(target=self._run_job, args=(locations,), daemon=True).start()

    def _run_job(self, locations):
        log(f"test drive {self.job['name']}: {[leg['to'] for leg in self.job['legs']]}")
        for leg in self.job["legs"]:
            if self.job_cancel.is_set():
                leg["status"] = "cancelled"
                continue
            leg["status"] = "driving"
            started = time.monotonic()
            pose = locations[leg["to"]]
            self._turn_first(pose)
            ok, detail = self._navigate(pose)
            leg["seconds"] = round(time.monotonic() - started, 1)
            leg["status"] = "ok" if ok else ("cancelled" if self.job_cancel.is_set() else f"failed: {detail}")
            log(f"  {leg['to']}: {leg['status']} in {leg['seconds']} s")
        self.job["running"] = False
        if not self.job["message"]:
            self.job["message"] = "finished"

    def _await(self, future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        return done.wait(timeout)

    def _turn_first(self, pose):
        """Same as the task: face the goal first when it is more than 90 deg off."""
        here = self.robot_pose()
        if not here or math.hypot(pose["x"] - here["x"], pose["y"] - here["y"]) < 0.5:
            return
        turn = math.atan2(pose["y"] - here["y"], pose["x"] - here["x"]) - here["yaw"]
        turn = math.atan2(math.sin(turn), math.cos(turn))
        if abs(turn) <= math.radians(90) or not self.spin_client.wait_for_server(timeout_sec=2.0):
            return
        from nav2_msgs.action import Spin
        goal = Spin.Goal()
        goal.target_yaw = float(turn)
        goal.time_allowance.sec = 20
        future = self.spin_client.send_goal_async(goal)
        if self._await(future, 5.0) and future.result() and future.result().accepted:
            result = future.result().get_result_async()
            while not self._await(result, 0.5):
                if self.job_cancel.is_set():
                    future.result().cancel_goal_async()
                    return

    def _navigate(self, pose):
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import NavigateToPose
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose["x"]), float(pose["y"])
        goal.pose.pose.orientation.z = math.sin(pose["yaw"] / 2)
        goal.pose.pose.orientation.w = math.cos(pose["yaw"] / 2)
        future = self.nav_client.send_goal_async(goal)
        if not self._await(future, 10.0) or not future.result() or not future.result().accepted:
            return False, "Nav2 did not accept the goal"
        handle = future.result()
        result = handle.get_result_async()
        deadline = time.monotonic() + 180.0
        while not self._await(result, 0.5):
            if self.job_cancel.is_set():
                handle.cancel_goal_async()
                return False, "cancelled"
            if time.monotonic() > deadline:
                handle.cancel_goal_async()
                return False, "took over 180 s"
        status = result.result().status
        return status == 4, f"Nav2 status {status}"  # 4 = SUCCEEDED

    # ---- map picture
    def map_png(self, which="auto"):
        """PNG of the live map (mapping) or the active map, with robot and locations drawn."""
        import numpy as np
        from PIL import Image, ImageDraw
        live = which == "live" or (which == "auto" and STACK.mapping_running() and self.live_map)
        if live and self.live_map:
            image, res, ox, oy = self.live_map[:4]
            locations = {}
        else:
            image, res, ox, oy, _ = self._static_map(active_map())
            locations = read_locations()
        known = np.where(image != 205)
        h, w = image.shape
        if len(known[0]):
            r0, r1 = max(0, known[0].min() - 20), min(h, known[0].max() + 20)
            c0, c1 = max(0, known[1].min() - 20), min(w, known[1].max() + 20)
        else:
            r0, r1, c0, c1 = 0, h, 0, w
        crop = image[r0:r1, c0:c1]
        scale = max(2, min(6, round(720 / max(crop.shape))))
        rgb = Image.fromarray(crop).convert("RGB").resize((crop.shape[1] * scale, crop.shape[0] * scale),
                                                          Image.NEAREST)
        draw = ImageDraw.Draw(rgb)

        def to_px(x, y):
            col = (x - ox) / res - c0
            row = (h - 1 - (y - oy) / res) - r0
            return col * scale, row * scale

        def arrow(pose, colour, label):
            px, py = to_px(pose["x"], pose["y"])
            size = 7 + scale
            tip = (px + size * 1.6 * math.cos(pose["yaw"]), py - size * 1.6 * math.sin(pose["yaw"]))
            draw.ellipse((px - size, py - size, px + size, py + size), outline=colour, width=3)
            draw.line((px, py, tip[0], tip[1]), fill=colour, width=3)
            if label:
                draw.text((px + size + 3, py - size - 3), label, fill=colour)

        colours = {"start": (120, 120, 120), "door": (220, 120, 0), "table": (0, 150, 80), "seats": (150, 60, 200)}
        for name, pose in locations.items():
            if name in colours:
                arrow(pose, colours[name], name)
        robot = self.robot_pose()
        if robot:
            arrow(robot, (30, 100, 230), "robot")
        buffer = io.BytesIO()
        rgb.save(buffer, format="PNG")
        return buffer.getvalue()


# ---------------------------------------------------------------- map saving and editing
def save_map(name, make_active):
    if not re.fullmatch(r"[A-Za-z0-9_]{3,40}", name):
        raise ValueError("map name: 3-40 letters, digits or _")
    if (MAPS_DIR / f"{name}.yaml").exists():
        raise ValueError(f"{name} already exists; pick a new name (e.g. the next version)")
    if not STACK.mapping_running():
        raise ValueError("mapping is not running: press Start mapping first")
    target = MAPS_DIR / name
    result = subprocess.run([str(NAV / "ros.sh"), "ros2", "run", "nav2_map_server", "map_saver_cli",
                             "-f", str(target)], cwd=str(NAV), capture_output=True, text=True, timeout=60)
    yaml_path = target.with_suffix(".yaml")
    if not yaml_path.exists():
        raise ValueError(f"map_saver failed: {(result.stdout + result.stderr)[-300:]}")
    # as before: keep an untouched copy, and treat grey (205) as unknown
    (MAPS_DIR / f"{name}_raw.pgm").write_bytes(target.with_suffix(".pgm").read_bytes())
    text = re.sub(r"^free_thresh: .*$", "free_thresh: 0.15", yaml_path.read_text(), flags=re.MULTILINE)
    yaml_path.write_text(text)
    log(f"map saved as {name} (+ {name}_raw.pgm)")
    if make_active:
        set_active_map(name)


def map_raw(name):
    if name not in list_maps():
        raise ValueError(f"no map called {name}")
    image, res, ox, oy = load_map_image(name)
    return {"name": name, "width": int(image.shape[1]), "height": int(image.shape[0]),
            "data": base64.b64encode(image.tobytes()).decode()}


def save_map_edit(name, data_b64):
    import numpy as np
    if name not in list_maps():
        raise ValueError(f"no map called {name}")
    image, _, _, _ = load_map_image(name)
    data = np.frombuffer(base64.b64decode(data_b64), dtype=np.uint8)
    if data.size != image.size:
        raise ValueError("edited map has the wrong size")
    data = data.reshape(image.shape)
    clean = np.full(image.shape, 205, dtype=np.uint8)
    clean[data < 100] = 0
    clean[data > 250] = 254
    pgm = map_yaml(name).with_suffix(".pgm")
    saved = backup(pgm)
    pgm.write_bytes(b"P5\n%d %d\n255\n" % (image.shape[1], image.shape[0]) + clean.tobytes())
    kind = lambda a: np.where(a < 100, 0, np.where(a > 250, 2, 1))  # wall / unknown / free
    changed = int((kind(clean) != kind(image)).sum())
    log(f"map {name} edited: {changed} cells changed (old copy {saved.name if saved else '-'})")
    return changed


# ---------------------------------------------------------------- host and review
def read_host():
    try:
        data = json.loads(HOST_FILE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        data = {}
    return {k: str(data.get(k) or "") for k in ("name", "drink", "interest")}


def write_host(values):
    clean = {k: str(values.get(k, "")).strip()[:60] for k in ("name", "drink", "interest")}
    backup(HOST_FILE)
    HOST_FILE.write_text(json.dumps(clean, indent=2) + "\n", encoding="utf-8")
    log(f"host details saved: {clean}")


REVIEW_PATTERNS = (
    ("guest", r"\[RECEPTIONIST1 GUEST \d\]:"), ("result", r"Guest \d name:|enrolled:"),
    ("heard", r"Heard (interest|favorite drink)"), ("drinks", r"Drinks seen|matched to"),
    ("vlm", r"VLM result|description spoken"), ("door", r"\[DOOR\] (Guest|'Guest)"),
    ("nav", r"\[TIMING\] (Navigate|Return|Turn to guest|Wait for guest|Face the)|turning to face it first"),
    ("problem", r"failed|Failed|ERROR|Traceback|Ignored quiet clip|Could not"),
    ("match", r"\[MATCH\]"), ("start", r"Start pose|Locations from"),
)


def review():
    try:
        text = (LOGS / "task.log").read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return {"events": [], "counts": {}, "captures": []}
    events = []
    for line in text.splitlines():
        for kind, pattern in REVIEW_PATTERNS:
            if re.search(pattern, line):
                events.append({"kind": kind, "text": line.strip()[:220]})
                break
    counts = collections.Counter(e["kind"] for e in events)
    captures = sorted(CAPTURE_DIR.glob("*.jpg"), key=lambda p: p.stat().st_mtime, reverse=True)[:12] \
        if CAPTURE_DIR.exists() else []
    return {"events": events[-200:], "counts": dict(counts), "captures": [p.name for p in captures]}


# ---------------------------------------------------------------- microphone
class Mic:
    RATE, CHUNK = 16000, 512

    def __init__(self):
        self.level_db = None
        self.meter_until = 0.0
        self.check = {"phase": "idle"}
        self._meter_thread = None
        self._whisper = None
        sys.path.insert(0, str(REPO))

    @staticmethod
    def db(value):
        return round(20 * math.log10(max(float(value), 1e-9)), 1)

    def _open(self):
        import pyaudio
        audio = pyaudio.PyAudio()
        stream = audio.open(format=pyaudio.paInt16, channels=1, rate=self.RATE, input=True,
                            frames_per_buffer=self.CHUNK)
        return audio, stream

    def meter_on(self):
        self.meter_until = time.monotonic() + 15.0
        if self._meter_thread is None or not self._meter_thread.is_alive():
            self._meter_thread = threading.Thread(target=self._meter, daemon=True)
            self._meter_thread.start()

    def _meter(self):
        import numpy as np
        try:
            audio, stream = self._open()
        except Exception as exc:
            log(f"mic meter failed: {exc}")
            return
        try:
            while time.monotonic() < self.meter_until:
                data = np.frombuffer(stream.read(self.CHUNK * 3, exception_on_overflow=False), np.int16)
                self.level_db = self.db(np.sqrt(np.mean((data / 32768.0) ** 2)))
        finally:
            stream.close()
            audio.terminate()
            self.level_db = None

    def start_check(self):
        if self.check.get("phase") in ("quiet", "speak", "analysing"):
            return False
        threading.Thread(target=self._check, daemon=True).start()
        return True

    def _record(self, stream, seconds):
        import numpy as np
        frames = [stream.read(self.CHUNK, exception_on_overflow=False)
                  for _ in range(int(self.RATE * seconds / self.CHUNK))]
        return np.frombuffer(b"".join(frames), np.int16)

    def _save(self, name, samples):
        path = RECORDINGS / f"{time.strftime('%H%M%S')}_{name}.wav"
        with wave.open(str(path), "wb") as handle:
            handle.setnchannels(1)
            handle.setsampwidth(2)
            handle.setframerate(self.RATE)
            handle.writeframes(samples.tobytes())
        return path

    def _check(self):
        """3 s quiet, then 5 s speech: levels, the task's gate verdict, and what Whisper hears."""
        import importlib
        import numpy as np
        try:
            audio, stream = self._open()
            self.check = {"phase": "quiet", "until": time.time() + 3.0}
            quiet = self._record(stream, 3.0)
            self.check = {"phase": "speak", "until": time.time() + 5.0}
            speech = self._record(stream, 5.0)
            stream.close()
            audio.terminate()
            self.check = {"phase": "analysing"}
            to_f = lambda s: s.astype(float) / 32768.0
            n = len(speech) // self.CHUNK * self.CHUNK
            rms = np.sqrt((to_f(speech[:n]).reshape(-1, self.CHUNK) ** 2).mean(1))
            loud = rms[rms >= np.percentile(rms, 70)]
            noise_db = self.db(np.sqrt(np.mean(to_f(quiet) ** 2)))
            voice_db = self.db(np.sqrt(np.mean(loud ** 2)))
            from robo_cup_robot.speech import speech_config as cfg
            from robo_cup_robot.speech.recorder import Recorder
            importlib.reload(cfg)  # use the values saved on the page, not the ones from panel start
            fake = type("R", (), {"CHUNK": self.CHUNK, "RATE": self.RATE})()
            gate_db = round(float(Recorder._loudest_above_noise_db(fake, speech, quiet[:3200])), 1)
            path = self._save("voice_check", speech)
            self._save("room_noise", quiet)
            heard = self._transcribe(path)
            snr = round(voice_db - noise_db, 1)
            self.check = {
                "phase": "done", "noise_db": noise_db, "voice_db": voice_db, "snr_db": snr,
                "verdict": "good" if snr > 20 else "ok" if snr > 10 else "poor",
                "gate_db": gate_db, "gate_needed": cfg.LOUDNESS_GATE_DB,
                "gate_pass": bool(gate_db >= cfg.LOUDNESS_GATE_DB),
                "clipped": int((np.abs(speech) > 32500).sum()), "heard": heard,
                "recording": path.name,
            }
            log(f"mic check: noise {noise_db} dBFS, voice {voice_db} dBFS, SNR {snr} dB, heard {heard!r}")
        except Exception as exc:
            self.check = {"phase": "error", "error": str(exc)}
            log(f"mic check failed: {exc}")

    def _transcribe(self, path):
        try:
            if self._whisper is None:
                from faster_whisper import WhisperModel
                from robo_cup_robot.speech import speech_config as cfg
                self._whisper = WhisperModel(cfg.WHISPER_MODEL, device="cpu", compute_type="int8",
                                             local_files_only=True)
            segments, _ = self._whisper.transcribe(str(path), beam_size=3)
            return " ".join(s.text.strip() for s in segments).strip()
        except Exception as exc:
            return f"(transcription failed: {exc})"


SETTINGS = {
    "LOUDNESS_GATE_DB": (0.0, 30.0, "Gate: dB above room noise a clip needs (0 = gate off)"),
    "LOUDNESS_GATE_SECONDS": (0.05, 2.0, "Gate: how long it must stay that loud (s)"),
    "MIC_INPUT_GAIN": (0.5, 6.0, "Gain for wake word and speech detection"),
    "SILENCE_LIMIT": (0.3, 3.0, "Silence that ends an answer (s)"),
    "MAX_RECORDING_DURATION": (3.0, 20.0, "Longest answer recording (s)"),
}


def read_settings():
    text = SPEECH_CONFIG.read_text(encoding="utf-8")
    values = {}
    for name, (low, high, label) in SETTINGS.items():
        match = re.search(rf"^{name}\s*=\s*([0-9.]+)", text, re.MULTILINE)
        values[name] = {"value": float(match.group(1)) if match else None,
                        "min": low, "max": high, "label": label}
    return values


def write_settings(changes):
    text = SPEECH_CONFIG.read_text(encoding="utf-8")
    saved = backup(SPEECH_CONFIG)
    for name, value in changes.items():
        if name not in SETTINGS:
            raise ValueError(f"unknown setting {name}")
        low, high, _ = SETTINGS[name]
        value = float(value)
        if not low <= value <= high:
            raise ValueError(f"{name} must be between {low} and {high}")
        text, count = re.subn(rf"^({name}\s*=\s*)[0-9.]+", rf"\g<1>{value:g}", text, count=1,
                              flags=re.MULTILINE)
        if count != 1:
            raise ValueError(f"{name} not found in speech_config.py")
    SPEECH_CONFIG.write_text(text, encoding="utf-8")
    log(f"mic settings saved {changes} (backup {saved.name if saved else '-'}); restart the task to use them")


# ---------------------------------------------------------------- web server
STACK, ROBOT, MIC = Stack(), Robot(), Mic()


def read_log(name, offset):
    path = LOGS / f"{name}.log"
    if not re.fullmatch(r"[a-z_0-9]+", name) or not path.exists():
        return {"text": "", "offset": 0}
    size = path.stat().st_size
    if offset < 0 or offset > size:
        offset = max(0, size - 30000)
    with open(path, "rb") as handle:
        handle.seek(offset)
        data = handle.read(400000).decode("utf-8", errors="ignore")
    lines = [line for line in data.splitlines(keepends=True) if not LOG_NOISE.search(line)]
    return {"text": "".join(lines), "offset": offset + len(data.encode("utf-8"))}


def speech_test(action):
    proc = STACK.extra.get("speech_test")
    if action == "stop":
        if proc and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
        return True, "stopped"
    if proc and proc.poll() is None:
        return False, "the speech test is already running"
    if find_stack_pids(("task_manager.main",)):
        return False, "end the task first: the task and the speech test would both use the mic"
    command = (f"cd {shlex.quote(str(REPO))} && PYTHONPATH={shlex.quote(str(REPO))}:$PYTHONPATH "
               f".robot-venv/bin/python -u {shlex.quote(str(PANEL / 'panel_speech_test.py'))} "
               f"{shlex.quote(str(RECORDINGS))}")
    STACK.extra["speech_test"] = STACK._spawn("speech_test", command)
    return True, "started"


def save_location(label, force):
    pose = ROBOT.robot_pose()
    if pose is None:
        raise ValueError("robot position unknown: Nav2 is not running or the pose is not set")
    if STACK.mapping_running():
        raise ValueError("this is the mapping map: save the map, make it active, then Start navigation only")
    if not force and (ROBOT.fit is None or ROBOT.fit < SAVE_MIN_FIT):
        raise ValueError(f"scan matches the map only {ROBOT.fit}% (need {SAVE_MIN_FIT}%): set the pose first, "
                         "or save anyway")
    write_location(label, pose)
    return {k: round(v, 3) for k, v in pose.items()}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, body, status=200, content_type="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _json_body(self):
        length = int(self.headers.get("Content-Length") or 0)
        return json.loads(self.rfile.read(length) or b"{}")

    def do_GET(self):
        url = urlparse(self.path)
        query = parse_qs(url.query)
        try:
            if url.path == "/":
                return self._send((PANEL / "index.html").read_bytes(), content_type="text/html; charset=utf-8")
            if url.path == "/api/status":
                if query.get("meter") == ["1"]:
                    MIC.meter_on()
                return self._send({
                    "phase": STACK.phase, "mode": STACK.mode, "processes": STACK.status(),
                    "task": task_state(STACK), "rates": ROBOT.rates(), "pose": ROBOT.pose, "fit": ROBOT.fit,
                    "ros_error": ROBOT.error, "mic_level": MIC.level_db, "mic_check": MIC.check,
                    "speech_test": "running" if STACK.extra.get("speech_test") and
                                   STACK.extra["speech_test"].poll() is None else "stopped",
                    "door": ROBOT.door_readout(), "job": ROBOT.job, "active_map": active_map(),
                    "mapping": STACK.mapping_running(),
                })
            if url.path == "/api/log":
                return self._send(read_log(query.get("name", ["task"])[0], int(query.get("offset", ["-1"])[0])))
            if url.path == "/api/poses":
                return self._send(read_locations())
            if url.path == "/api/maps":
                return self._send({"maps": list_maps(), "active": active_map(), "locations": read_locations()})
            if url.path == "/api/map.png":
                return self._send(ROBOT.map_png(query.get("which", ["auto"])[0]), content_type="image/png")
            if url.path == "/api/map/raw":
                return self._send(map_raw(query.get("name", [active_map()])[0]))
            if url.path == "/api/settings":
                return self._send(read_settings())
            if url.path == "/api/host":
                return self._send(read_host())
            if url.path == "/api/review":
                return self._send(review())
            if url.path == "/api/recordings":
                files = sorted(RECORDINGS.glob("*.wav"), key=lambda p: p.stat().st_mtime, reverse=True)[:25]
                return self._send([p.name for p in files])
            if url.path.startswith("/rec/") or url.path.startswith("/cap/"):
                folder, name = (RECORDINGS, url.path[5:]) if url.path.startswith("/rec/") else (CAPTURE_DIR, url.path[5:])
                path = folder / name
                if re.fullmatch(r"[A-Za-z0-9_.+-]+\.(wav|jpg)", name) and path.exists():
                    return self._send(path.read_bytes(),
                                      content_type="audio/wav" if name.endswith(".wav") else "image/jpeg")
        except Exception as exc:
            return self._send({"ok": False, "message": str(exc)}, 400)
        self._send({"error": "not found"}, 404)

    def do_POST(self):
        url = urlparse(self.path)
        try:
            body = self._json_body()
            if url.path == "/api/start":
                mode = body.get("mode", "task")
                if mode not in MODE_LABELS:
                    raise ValueError("unknown mode")
                return self._send({"ok": STACK.start(mode)})
            if url.path == "/api/stop":
                return self._send({"ok": STACK.stop_all()})
            if url.path == "/api/stop_motion":
                stopped_task = STACK.stop_task_only() if body.get("task", True) else False
                threading.Thread(target=ROBOT.stop_motion, daemon=True).start()
                return self._send({"ok": True, "task_stopped": stopped_task})
            if url.path == "/api/drive":
                ROBOT.drive(body.get("lin", 0), body.get("ang", 0))
                return self._send({"ok": True})
            if url.path == "/api/pose":
                if "preset" in body:
                    pose = read_locations()[body["preset"]]
                    x, y, yaw = pose["x"], pose["y"], pose["yaw"]
                else:
                    x, y, yaw = float(body["x"]), float(body["y"]), math.radians(float(body["yaw_deg"]))
                return self._send({"ok": ROBOT.set_pose(x, y, yaw)})
            if url.path == "/api/location/save":
                return self._send({"ok": True, "pose": save_location(body["name"], bool(body.get("force")))})
            if url.path == "/api/goto":
                stops = body.get("stops") or [body["name"]]
                ROBOT.start_job(body.get("label", "go to " + " → ".join(stops)), stops)
                return self._send({"ok": True})
            if url.path == "/api/map/active":
                set_active_map(body["name"])
                return self._send({"ok": True})
            if url.path == "/api/map/save":
                save_map(body["name"], bool(body.get("make_active", True)))
                return self._send({"ok": True})
            if url.path == "/api/map/edit":
                return self._send({"ok": True, "changed": save_map_edit(body["name"], body["data"])})
            if url.path == "/api/host":
                write_host(body)
                return self._send({"ok": True})
            if url.path == "/api/mic/check":
                return self._send({"ok": MIC.start_check()})
            if url.path == "/api/speech_test":
                ok, message = speech_test(body.get("action", "start"))
                return self._send({"ok": ok, "message": message})
            if url.path == "/api/settings":
                write_settings(body)
                return self._send({"ok": True})
            if url.path == "/api/door_trigger":
                write_door_trigger(body)
                return self._send({"ok": True})
            if url.path == "/api/task_command":
                if body.get("command") not in ("go", "guest_here"):
                    raise ValueError("unknown command")
                return self._send({"ok": ROBOT.send_command(body["command"])})
        except Exception as exc:
            return self._send({"ok": False, "message": str(exc)}, 400)
        self._send({"error": "not found"}, 404)


def main():
    log(f"control panel on http://{HOST}:{PORT}")
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        log("control panel closed (the robot stack keeps running; use End everything to stop it)")


if __name__ == "__main__":
    main()
