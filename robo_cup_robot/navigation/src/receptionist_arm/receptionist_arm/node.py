#!/usr/bin/env python3
"""Wei Heng receptionist arm coordinator, ROS 2 Humble.

LIVE MODE IS A NEW INDEPENDENT SERIAL/ROS 2 CONTROLLER THAT OPENS THE ARM ESP32
USB SERIAL PORT DIRECTLY. IT DOES NOT CALL OR IMPORT ACTIVE_C21N. It is the
only ARM serial owner for this receptionist task; do not open a competing
serial monitor/bridge against the *same* ARM device.

Behavior: safety inputs -> auto-X on fresh J0 -> auto-home -> wait seat-facing event ->
sequential HOME->READY->proposed pointing pose -> publish done.

IMPORTANT: physical path has NOT been verified; approval receipt is required
for live motion. Initial J3 can be auto-cleared ONCE ONLY when safety/status
inputs are fresh, base stationary and Serial authority is confirmed. A second
J3 or fault during/after homing LATCHES FAILED; no further R is sent.
Physical emergency stop is always required, not a ROS topic.
"""
import json
import math
import time
from pathlib import Path

from .logic import (FIRMWARE_LIMITS, JOINT_NAMES, check_approval, load_plan,
                    load_retract, parse_j, step_done, within_joint_limits)

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, String
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory

DEFAULT_PORT = ('/dev/serial/by-id/'
                'usb-Espressif_USB_JTAG_serial_debug_unit_50:78:7D:17:3B:84-if00')


class ReceptionistArm(Node):
    def __init__(self):
        super().__init__('wei_heng_receptionist_arm')
        self.declare_parameter('dry_run', True)
        self.declare_parameter('serial_port', DEFAULT_PORT)
        self.declare_parameter('baud', 115200)
        self.declare_parameter('plan_file', '')
        self.declare_parameter('approval_file', '')
        self.declare_parameter('home_timeout_sec', 180.0)
        self.declare_parameter('step_timeout_sec', 75.0)
        self.declare_parameter('pwm_source_timeout_sec', 3.5)
        self.declare_parameter('joint_tolerance_rad', 0.015)
        self.declare_parameter('safety_fresh_sec', 2.0)
        self.declare_parameter('stationary_hold_sec', 0.75)
        self.declare_parameter('console_joint_hz', 2.0)
        self.declare_parameter('startup_stop_timeout_sec', 3.0)
        self.declare_parameter('max_startup_j3_auto_resets', 1)

        self.dry_run = bool(self.get_parameter('dry_run').value)
        self.home_timeout = float(self.get_parameter('home_timeout_sec').value)
        self.step_timeout = float(self.get_parameter('step_timeout_sec').value)
        self.source_timeout = float(self.get_parameter('pwm_source_timeout_sec').value)
        self.tolerance = float(self.get_parameter('joint_tolerance_rad').value)
        self.safety_fresh = float(self.get_parameter('safety_fresh_sec').value)
        self.stable_sec = float(self.get_parameter('stationary_hold_sec').value)
        self.console_joint_hz = float(self.get_parameter('console_joint_hz').value)
        self.startup_stop_timeout = float(self.get_parameter('startup_stop_timeout_sec').value)
        self.max_fault_resets = int(self.get_parameter('max_startup_j3_auto_resets').value)
        if self.max_fault_resets != 1:
            raise RuntimeError('Startup fault recovery is limited to ONE auto-R per launch')
        if not 1.0 <= self.startup_stop_timeout <= 10.0:
            raise RuntimeError('startup_stop_timeout_sec must be [1, 10]')
        if not 0.0 <= self.console_joint_hz <= 20.0:
            raise RuntimeError('console_joint_hz must be in [0,20]')
        self.last_joint_print = 0.0
        if not (0.005 <= self.tolerance <= 0.035):
            raise RuntimeError('joint_tolerance_rad must be 0.005 to 0.035')
        if self.safety_fresh > 5.0 or self.safety_fresh <= 0.0:
            raise RuntimeError('safety_fresh_sec must be in (0,5]')
        share = Path(get_package_share_directory('receptionist_arm'))
        plan_file = self.get_parameter('plan_file').value or str(share / 'config' / 'pointing_plan.json')
        self.plan, self.steps = load_plan(plan_file)
        # Optional retract (pointing pose -> home pose). After it the arm is
        # back in WAIT_SEAT and can point again without relaunching.
        self.retract_steps = load_retract(self.plan)
        self.active_steps = self.steps
        self.retract_req = (False, 0.0)
        approval_file = self.get_parameter('approval_file').value
        if not self.dry_run:
            if not approval_file or not Path(approval_file).is_file():
                raise RuntimeError('LIVE BLOCKED: approved physical-path receipt file required')
            check_approval(approval_file, self.plan)

        self.phase = 'WAIT_SAFETY'
        self.error = ''
        self.safety = {}  # name -> (value, monotonic timestamp)
        self.seat = (False, 0.0)
        self.seat_held_since = None
        self.last_q = None
        self.last_j = None
        self.fw_state = None
        self.control_source = None
        self.source_at = 0.0
        self.homing_command_at = None
        self.homing_seen_active = False
        self.homing_done_info = False
        self.homing_skipped = False
        self.authority_refresh_deadline = None
        self.step_index = -1
        self.step_started_at = None
        self.step_within_since = None
        self.status_sent = 0.0
        self.last_probe = 0.0
        self.serial = None
        self.rx_buffer = bytearray()
        self.demo_end_at = None
        self.last_motion_send = None
        # Single-shot startup recovery only. If hardware reports J3 before any
        # homing or arm motion this launch, one R may be sent after confirming
        # fresh supervisor conditions and Serial authority. Recurrent J3 locks out.
        self.stop_sent_at = None
        self.stop_ack_at = None
        self.fault_at = None
        self.fault_count = 0
        self.fault_reason = ''
        self.fault_resets_used = 0
        self.initial_j3_recovery_eligible = False
        self.startup_auto_reset_consumed = False
        self.reset_sent_at = None
        self.reset_ack_at = None

        self.create_subscription(Bool, '/receptionist_arm/safety_clear',
                                 lambda m: self.set_safety('safety_clear', m.data), 10)
        self.create_subscription(Bool, '/receptionist_arm/base_stationary',
                                 lambda m: self.set_safety('base_stationary', m.data), 10)
        self.create_subscription(Bool, '/receptionist_arm/gripper_empty',
                                 lambda m: self.set_safety('gripper_empty', m.data), 10)
        self.create_subscription(Bool, '/receptionist/seat_facing_ready', self.seat_cb, 10)
        self.create_subscription(Bool, '/receptionist_arm/retract_request',
                                 lambda m: setattr(self, 'retract_req', (bool(m.data), time.monotonic())), 10)

        self.pub_status = self.create_publisher(String, '/receptionist_arm/status', 10)
        # Live raw serial monitor topic; one port owner, many ROS subscribers.
        self.pub_raw = self.create_publisher(String, '/receptionist_arm/raw_serial', 50)
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE)
        self.pub_done = self.create_publisher(Bool, '/receptionist_arm/pointing_done', latch)
        self.pub_motion = self.create_publisher(Bool, '/receptionist_arm/moving', 10)
        self.pub_recovery = self.create_publisher(Bool, '/receptionist_arm/recovery_required', latch)
        self.pub_joints = self.create_publisher(JointState,
                             '/receptionist_arm/sim_joint_states' if self.dry_run
                             else '/arm_pose_preview/joint_states', 10)

        if self.dry_run:
            # Simulation only; never opens serial; no motion is sent to hardware.
            self.fw_state = 0
            self.last_q = [0.0491, 0.3000, -1.2000, 1.2595, -1.5160, 0.0400]
            self.last_j = time.monotonic()
            self.control_source = 'Serial'
            self.source_at = time.monotonic()
            self.get_logger().warning('DRY RUN ONLY: fake ESP32 feedback and movement; no hardware controlled')
        else:
            try:
                import serial
                port = str(self.get_parameter('serial_port').value)
                if not Path(port).exists():
                    raise FileNotFoundError(port)
                # No second serial owner permitted; Linux exclusive open.
                self.serial = serial.Serial(port=port, baudrate=int(self.get_parameter('baud').value),
                                            timeout=0, write_timeout=0.5, exclusive=True)
                self.serial.rts = False
                self.serial.dtr = True
                self.get_logger().info(f'INDEPENDENT ARM SERIAL MONITOR / CONTROLLER: {port} @ {self.get_parameter("baud").value}; exclusive owner; NO C21N process needed')
            except Exception:
                self.get_logger().error('Cannot open ARM ESP32 serial. Verify correct port, permissions and that no other program owns this same device.')
                raise
        self.timer = self.create_timer(0.04, self.tick)
        self.say('Started: waiting for live safety inputs before homing; one run per launch')

    def say(self, msg):
        self.get_logger().info(msg)
        self.publish_status(force=True)

    def set_safety(self, name, val):
        self.safety[name] = (bool(val), time.monotonic())

    def seat_cb(self, msg):
        self.seat = (bool(msg.data), time.monotonic())

    def enter_fault_hold(self, reason):
        if self.phase in ('FAILED', 'DONE'):
            return
        if self.phase == 'FAULT_HOLD':
            return  # Repeated J3 telemetry from the SAME incident is not a second fault.
        prior = self.phase
        self.fault_count += 1
        self.fault_reason = reason
        self.fault_at = time.monotonic()
        self.last_q = None
        self.initial_j3_recovery_eligible = (
            self.fault_count == 1 and not self.startup_auto_reset_consumed
            and self.fault_resets_used == 0
            and self.homing_command_at is None
            and prior in ('WAIT_SAFETY', 'STOPPING_PRE_HOME')
        )
        if prior in ('HOMING', 'MOVING', 'RETRACTING', 'STOPPING_PRE_HOME') and self.serial is not None:
            try:
                self.serial.write(b'X\n'); self.serial.flush()
            except Exception:
                pass
        if not self.initial_j3_recovery_eligible:
            self.fail('J3 after startup recovery or during arm motion: STOP, no further R; ' + reason)
            return
        self.phase = 'FAULT_HOLD'
        self.get_logger().warning('Startup J3 detected. Awaiting fresh safety inputs and Serial authority for ONE automatic R: ' + reason)
        self.publish_status(force=True)

    def start_homing(self, now):
        self.phase = 'HOMING'
        self.homing_command_at = now
        self.homing_seen_active = False
        self.homing_done_info = False
        try:
            self.serial_send('H')
        except Exception as exc:
            self.fail('Cannot send H: ' + str(exc))
            return
        if self.dry_run:
            self.fw_state = 1
            self.homing_seen_active = True
            self.demo_end_at = now + 2.0
        self.say('Auto-home sent after verified J0 + X stop acknowledgment')

    def safety_ready(self):
        now = time.monotonic()
        return all(name in self.safety and self.safety[name][0] and
                   now - self.safety[name][1] <= self.safety_fresh
                   for name in ('safety_clear', 'base_stationary', 'gripper_empty'))

    def seat_ready(self):
        now = time.monotonic()
        return self.seat[0] and now - self.seat[1] <= self.safety_fresh

    def source_ready(self):
        return self.control_source == 'Serial' and time.monotonic() - self.source_at < self.source_timeout

    def j_ready(self):
        return (self.fw_state == 2 and self.last_j is not None and
                time.monotonic() - self.last_j < 0.65 and self.last_q is not None and
                within_joint_limits(self.last_q))

    def serial_send(self, command):
        # The *only* method allowed to talk to ESP32. Never publish unguarded raw serial ROS topics.
        if self.dry_run:
            self.get_logger().info('SIM -> ESP32: ' + command)
        else:
            self.serial.write((command + '\n').encode('ascii'))
            self.serial.flush()
            self.get_logger().info('-> ESP32: ' + command)
        self.last_motion_send = time.monotonic() if command != '?' else self.last_motion_send

    def serial_poll(self):
        if self.serial is None:
            return
        try:
            data = self.serial.read(min(max(self.serial.in_waiting, 1), 4096))
            if data:
                self.rx_buffer.extend(data)
            if len(self.rx_buffer) > 16384:
                self.rx_buffer.clear()
                self.fail('SERIAL BUFFER OVERFLOW')
                return
            for _ in range(60):
                pos = self.rx_buffer.find(b'\n')
                if pos < 0:
                    break
                line = bytes(self.rx_buffer[:pos]).decode('ascii', errors='replace').strip()
                del self.rx_buffer[:pos+1]
                self.line_received(line)
        except Exception as exc:
            self.fail('Serial read failure: ' + str(exc))

    def line_received(self, line):
        if not line:
            return
        now = time.monotonic()
        raw_msg = String()
        raw_msg.data = line
        self.pub_raw.publish(raw_msg)
        if line.startswith('I control '):
            source = line[len('I control '):].split(';', 1)[0].strip()
            if source in ('Serial', 'RC', 'ROS'):
                self.control_source = source
                self.source_at = now
        parsed = parse_j(line)
        if parsed is not None:
            if self.console_joint_hz > 0 and now - self.last_joint_print >= 1.0/self.console_joint_hz:
                self.get_logger().info('ARM SERIAL J: ' + line)
                self.last_joint_print = now
            state, q = parsed
            self.fw_state = state
            self.last_j = now
            if state == 1:
                self.homing_seen_active = True
            self.last_q = q if state == 2 and within_joint_limits(q) else None
            if state == 3 and self.phase not in ('FAULT_HOLD', 'FAILED', 'DONE', 'RESETTING'):
                self.enter_fault_hold('ESP32 reported J3; cause may be tracking fault, switch contact or collision')
            elif state == 3 and self.phase == 'RESETTING' and self.reset_ack_at is not None:
                self.fail('J3 persisted after reset acknowledgment: STOP, no second R')
            return
        if line.startswith('I stopped') and self.phase == 'STOPPING_PRE_HOME':
            self.stop_ack_at = now
        if line.startswith('I fault cleared:') and self.phase == 'RESETTING':
            self.reset_ack_at = now
        if line == 'I HOMED' or line.startswith('I HOMED '):
            self.homing_done_info = True
        if line.startswith('F '):
            self.fault_reason = line
            if self.phase == 'RESETTING' and self.reset_ack_at is None:
                # The old fault message can arrive after sending R; do not
                # count this as new hardware recovery. A reset timeout fails.
                self.get_logger().warning('Fault log during startup R: '+line)
            elif self.fw_state == 3 and self.phase != 'FAULT_HOLD':
                self.enter_fault_hold('ESP32: ' + line)
            elif self.phase in ('HOMING', 'MOVING', 'RETRACTING', 'RESETTING'):
                self.enter_fault_hold('ESP32: ' + line)
        if line.startswith(('I HOMED', 'I homing', 'I control', 'I joint_', 'I stopped')):
            self.get_logger().info('ESP32: ' + line)

    def publish_joint_feedback(self):
        if (self.last_q is None or self.fw_state != 2 or self.last_j is None
                or time.monotonic() - self.last_j > 0.65):
            return
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(JOINT_NAMES) + ['left_finger_joint']
        m.position = list(self.last_q)
        self.pub_joints.publish(m)

    def publish_status(self, force=False):
        now = time.monotonic()
        if not force and now - self.status_sent < 1.0:
            return
        self.status_sent = now
        msg = String()
        msg.data = json.dumps({
            'phase': self.phase, 'dry_run': self.dry_run, 'firmware_state': self.fw_state,
            'source': self.control_source, 'safety_fresh': self.safety_ready(),
            'seat_event_fresh': self.seat_ready(), 'step': self.step_index,
            'step_total': len(self.active_steps), 'error': self.error,
            'pointing_complete': self.phase == 'DONE',
            'startup_x_ack': self.stop_ack_at is not None,
            'fault_resets_used': self.fault_resets_used,
            'max_fault_resets': self.max_fault_resets,
            'fault_reason': self.fault_reason,
            'recovery_requires_operator': False,
            'startup_auto_reset_consumed': self.startup_auto_reset_consumed,
            'startup_j3_auto_reset_pending': self.phase == 'FAULT_HOLD' and self.initial_j3_recovery_eligible
        }, separators=(',', ':'))
        self.pub_status.publish(msg)
        self.pub_done.publish(Bool(data=self.phase == 'DONE'))
        self.pub_motion.publish(Bool(data=self.phase in ('HOMING', 'MOVING', 'RETRACTING')))
        self.pub_recovery.publish(Bool(data=self.phase == 'FAULT_HOLD'))

    def fail(self, reason):
        if self.phase in ('FAILED', 'DONE'):
            return
        prior_phase = self.phase
        self.phase = 'FAILED'
        self.error = reason
        self.get_logger().error('FAIL-CLOSED: ' + reason)
        # Best-effort deceleration, NEVER represents a physical power-level E-stop.
        if prior_phase in ('HOMING', 'MOVING', 'RETRACTING') and self.serial is not None:
            try:
                self.serial.write(b'X\n')
                self.serial.flush()
            except Exception:
                pass
        self.publish_status(force=True)

    def tick(self):
        self.serial_poll()
        self.publish_joint_feedback()
        now = time.monotonic()
        if self.dry_run:
            self.last_j = now
            self.source_at = now
            if self.demo_end_at is not None and now >= self.demo_end_at:
                if self.phase == 'HOMING':
                    self.fw_state = 2
                    self.last_q = [0.0491, 0.3000, -1.2000, 1.2595, -1.5160, 0.0400]
                    self.homing_done_info = True
                elif self.phase in ('MOVING', 'RETRACTING') and self.step_index >= 0:
                    i, value = self.active_steps[self.step_index]
                    self.last_q[i] = value
                self.demo_end_at = None
        else:
            # Refresh actual serial authority while waiting and moving.
            # Keep probing in DONE too: a retract needs fresh Serial authority.
            if now - self.last_probe >= 1.5 and self.phase not in ('HOMING', 'FAILED'):
                self.last_probe = now
                try:
                    self.serial_send('?')
                except Exception as exc:
                    self.fail('Serial status probe failed: ' + str(exc))
        if self.phase == 'FAILED':
            self.publish_status()
            return
        if self.phase == 'DONE':
            self.publish_status()
            want, at = self.retract_req
            if (self.retract_steps and want and now - at <= self.safety_fresh
                    and self.safety_ready() and self.j_ready() and self.source_ready()):
                self.phase = 'RETRACTING'
                self.active_steps = self.retract_steps
                self.step_index = -1
                self.say('Retract requested: moving back to the home pose')
            return
        if self.phase == 'FAULT_HOLD':
            self.publish_status()
            # Automatic ONCE for a fault latched at startup, never for homing/
            # movement faults, stale data, RC/ROS authority or an unsafe base.
            if not self.initial_j3_recovery_eligible or self.startup_auto_reset_consumed:
                self.fail('J3 recovery ineligible; no R sent')
                return
            if (self.safety_ready() and self.source_ready()
                    and self.last_j is not None and now-self.last_j < 0.6
                    and self.fw_state == 3):
                self.initial_j3_recovery_eligible = False
                self.startup_auto_reset_consumed = True  # consume BEFORE serial I/O
                self.fault_resets_used += 1
                self.phase = 'RESETTING'
                self.reset_sent_at = now
                self.reset_ack_at = None
                try:
                    self.serial_send('R')
                except Exception as exc:
                    self.fail('Startup R serial send failed: '+str(exc))
                    return
                if self.dry_run:
                    self.fw_state = 0
                    self.last_q = None
                    self.reset_ack_at = now  # Simulated I fault cleared.
                self.say('First startup J3: AUTO R sent (1/1); awaiting I fault cleared + fresh J0, then X->H')
            return
        if self.phase == 'RESETTING':
            if not self.safety_ready():
                self.fail('Recovery safety inputs stale or false')
                return
            if now - self.reset_sent_at > 5.0:
                self.fail('Startup R failed to receive confirmed J0 + I fault cleared within 5 sec; no retry')
                return
            if (self.reset_ack_at is not None and self.fw_state == 0
                    and self.last_j is not None and self.last_j > self.reset_sent_at
                    and now - self.last_j < 0.6):
                self.phase = 'WAIT_SAFETY'
                self.last_probe = 0.0
                self.say('Startup R acknowledged; automatic X→H proceeds after fresh checks (one-shot R exhausted)')
            return
        self.publish_status()
        if self.phase in ('HOMING', 'MOVING', 'RETRACTING') and not self.safety_ready():
            self.fail('A safety input went false/stale; motion not permitted')
            return
        if self.phase == 'STOPPING_PRE_HOME':
            if not self.safety_ready() or not self.source_ready():
                self.fail('Lost safety/source during automatic X-before-H')
                return
            if now - self.stop_sent_at > self.startup_stop_timeout:
                self.fail('No I stopped acknowledgment for startup X; not sending H')
                return
            if (self.stop_ack_at is not None and self.fw_state == 0 and
                    self.last_j is not None and self.last_j > self.stop_sent_at and
                    now - self.last_j < 0.6):
                self.start_homing(now)
            return
        if self.phase == 'WAIT_SAFETY':
            if not self.safety_ready():
                return
            if self.last_j is None or now - self.last_j > 1.5:
                return
            if not self.source_ready():
                return
            if self.fw_state == 2 and self.j_ready():
                self.homing_skipped = True
                self.phase = 'WAIT_SEAT'
                self.say('Already homed (fresh J2); skip unnecessary homing. Waiting seat-facing event.')
                return
            if self.fw_state == 3:
                self.enter_fault_hold('Startup J3 latched: eligible for ONE automatic R after fresh conditions')
                return
            if self.fw_state == 1:
                self.fail('Arm was homing before this coordinator started; ambiguous ownership')
                return
            if self.fw_state == 0:
                self.phase = 'STOPPING_PRE_HOME'
                self.stop_sent_at = now
                self.stop_ack_at = None
                try:
                    self.serial_send('X')
                except Exception as exc:
                    self.fail('Cannot send startup X: ' + str(exc))
                    return
                if self.dry_run:
                    self.stop_ack_at = now  # Simulated I stopped; no real port.
                self.say('Automatic X before H; awaiting I stopped and fresh J0')
            return
        if self.phase == 'HOMING':
            if (self.control_source in ('RC', 'ROS') and self.source_at >= self.homing_command_at):
                self.fail('RC/ROS took control during homing; physical homing abort needed')
                return
            if now - self.homing_command_at > self.home_timeout:
                self.fail('Homing timeout; inspect switches and physical clearance')
            elif self.j_ready() and (self.homing_seen_active or self.homing_done_info):
                self.phase = 'WAIT_SEAT'
                self.authority_refresh_deadline = now + 6.0
                self.last_probe = 0.0  # Trigger a fresh I control status query after long homing.
                self.say('Homed; rechecking serial authority, then waiting seat-facing event')
            return
        if self.phase == 'WAIT_SEAT':
            if not self.j_ready():
                self.fail('Missing fresh homed encoder J2 before gesture')
                return
            if not self.source_ready():
                if (self.authority_refresh_deadline is not None and
                        now < self.authority_refresh_deadline and
                        self.control_source not in ('RC', 'ROS')):
                    return  # Allow ? status reply after multi-minute homing.
                self.fail('Control source is not freshly Serial: RC/ROS priority or no reply')
                return
            self.authority_refresh_deadline = None
            if self.seat_ready() and self.safety_ready():
                if self.seat_held_since is None:
                    self.seat_held_since = now
                if now - self.seat_held_since >= self.stable_sec:
                    self.phase = 'MOVING'
                    self.active_steps = self.steps
                    self.step_index = -1
                    self.say('Received sustained seat-facing-ready; moving only on current fresh J2')
            else:
                self.seat_held_since = None
            return
        if self.phase in ('MOVING', 'RETRACTING'):
            if not self.j_ready():
                self.fail('Stale/invalid ESP32 J2 during motion')
                return
            if not self.source_ready():
                self.fail('Serial control authority lost (RC/ROS took priority)')
                return
            if self.step_index < 0:
                self.start_step(0)
                return
            if now - self.step_started_at > self.step_timeout:
                self.fail(f'A{self.active_steps[self.step_index][0]} motion timeout, no fresh reached target')
                return
            if step_done(self.last_q, self.active_steps[self.step_index], self.tolerance):
                if self.step_within_since is None:
                    self.step_within_since = now
                elif now - self.step_within_since >= self.stable_sec:
                    next_i = self.step_index + 1
                    if next_i >= len(self.active_steps) and self.phase == 'RETRACTING':
                        # Back home: ready to point again on a NEW seat-facing event.
                        self.phase = 'WAIT_SEAT'
                        self.active_steps = self.steps
                        self.step_index = -1
                        self.seat = (False, 0.0)
                        self.seat_held_since = None
                        self.retract_req = (False, 0.0)
                        self.say('RETRACTED to home pose; waiting for the next seat-facing event')
                    elif next_i >= len(self.active_steps):
                        self.phase = 'DONE'
                        self.say('POINTING_DONE based on stable J2 encoder feedback; no servo command')
                    else:
                        self.start_step(next_i)
            else:
                self.step_within_since = None

    def start_step(self, step_index):
        if not self.j_ready() or not self.source_ready() or not self.safety_ready():
            self.fail('Command gate lost before sending next A target')
            return
        i, q = self.active_steps[step_index]
        lo, hi = FIRMWARE_LIMITS[i]
        if not lo <= q <= hi:
            self.fail('Target out of joint limit')
            return
        self.step_index = step_index
        self.step_started_at = time.monotonic()
        self.step_within_since = None
        try:
            self.serial_send(f'A {i} {q:.5f}')
        except Exception as exc:
            self.fail('Could not send A target: ' + str(exc))
            return
        if self.dry_run:
            self.demo_end_at = time.monotonic() + 0.35
        label = 'Retract step' if self.phase == 'RETRACTING' else 'Step'
        self.say(f'{label} {step_index+1}/{len(self.active_steps)}: A{i} {q:+.5f} radians')

    def destroy_node(self):
        if self.serial is not None:
            self.serial.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ReceptionistArm()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
