"""In-process dry-run state-machine test without a ROS installation.
Stubs rclpy interfaces. Verifies automatic home, travelling WAIT_SEAT and gesture order.
"""
import importlib
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]


class Message:
    def __init__(self, data=None):
        self.data = data


class JointState:
    def __init__(self):
        self.header = types.SimpleNamespace(stamp=None)
        self.name = []
        self.position = []


class Publisher:
    def __init__(self):
        self.sent = []
    def publish(self, value):
        self.sent.append(value)


class Logger:
    def __init__(self):
        self.lines = []
    def info(self, s):
        self.lines.append(s)
    warning = info
    error = info


class MockNode:
    def __init__(self, name):
        self.name = name
        self.params = {}
        self.publishers = {}
        self.logger = Logger()
    def declare_parameter(self, name, default):
        self.params[name] = default
    def get_parameter(self, name):
        return types.SimpleNamespace(value=self.params[name])
    def create_subscription(self, *args):
        return None
    def create_publisher(self, _, topic, *args):
        p = Publisher()
        self.publishers[topic] = p
        return p
    def create_timer(self, period, fn):
        self.timer_fn = fn
        return fn
    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: None))
    def get_logger(self):
        return self.logger
    def destroy_node(self):
        pass


def load_with_stubs():
    rclpy = types.ModuleType('rclpy')
    rclpy.init = lambda **kw: None
    rclpy.shutdown = lambda: None
    rclpy.spin = lambda *_: None
    sub = types.ModuleType('rclpy.node'); sub.Node = MockNode
    qos = types.ModuleType('rclpy.qos')
    qos.QoSProfile = lambda **kw: object()
    qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE=1)
    qos.DurabilityPolicy = types.SimpleNamespace(TRANSIENT_LOCAL=1)
    std = types.ModuleType('std_msgs'); stdmsg = types.ModuleType('std_msgs.msg')
    stdmsg.Bool = Message; stdmsg.String = Message
    sensor = types.ModuleType('sensor_msgs'); sensormsg = types.ModuleType('sensor_msgs.msg')
    sensormsg.JointState = JointState
    am = types.ModuleType('ament_index_python')
    amp = types.ModuleType('ament_index_python.packages')
    amp.get_package_share_directory = lambda *_: str(ROOT)
    modules = {'rclpy':rclpy, 'rclpy.node':sub, 'rclpy.qos':qos,
               'std_msgs':std, 'std_msgs.msg':stdmsg, 'sensor_msgs':sensor,
               'sensor_msgs.msg':sensormsg, 'ament_index_python':am,
               'ament_index_python.packages':amp}
    with patch.dict(sys.modules, modules):
        if 'receptionist_arm.node' in sys.modules:
            del sys.modules['receptionist_arm.node']
        mod = importlib.import_module('receptionist_arm.node')
        return mod


class TestSimulator(unittest.TestCase):
    def test_autohome_then_wait_base_then_point_once(self):
        mod = load_with_stubs()
        now = [10.0]
        with patch.object(mod.time, 'monotonic', lambda: now[0]):
            n = mod.ReceptionistArm()
            self.assertEqual(n.phase, 'WAIT_SAFETY')
            for _ in range(3):
                n.tick(); now[0] += .04
            self.assertEqual(n.phase, 'WAIT_SAFETY')
            for key in ('safety_clear', 'base_stationary', 'gripper_empty'):
                n.set_safety(key, True)
            n.tick(); now[0] += .04
            self.assertEqual(n.phase, 'STOPPING_PRE_HOME')
            now[0] += .05; n.tick()
            self.assertEqual(n.phase, 'HOMING')
            for i in range(80):
                now[0] += .05
                # Simulate 5Hz supervisor data.
                if i % 4 == 0:
                    for key in ('safety_clear', 'base_stationary', 'gripper_empty'):
                        n.set_safety(key, True)
                n.tick()
                if n.phase == 'WAIT_SEAT':
                    break
            self.assertEqual(n.phase, 'WAIT_SEAT')
            # Base travels after homing: no fault, but cannot command arm motion.
            n.set_safety('base_stationary', False)
            for i in range(20):
                now[0] += .1
                n.set_safety('safety_clear', True)
                n.set_safety('gripper_empty', True)
                n.set_safety('base_stationary', False)
                n.seat_cb(Message(True))
                n.tick()
            self.assertEqual(n.phase, 'WAIT_SEAT')
            # Base reaches seat and remains stopped, seat event held true.
            for i in range(260):
                now[0] += .10
                for key in ('safety_clear', 'base_stationary', 'gripper_empty'):
                    n.set_safety(key, True)
                n.seat_cb(Message(True))
                n.tick()
                if n.phase == 'DONE':
                    break
            self.assertEqual(n.phase, 'DONE', n.error)
            sent = [s[len('SIM -> ESP32: '):] for s in n.logger.lines if s.startswith('SIM -> ESP32: ')]
            self.assertEqual(sent, ['X', 'H', 'A 0 1.06000', 'A 1 -0.35000', 'A 2 0.90000',
                                    'A 3 -1.50000', 'A 4 -0.20000', 'A 3 -0.50000',
                                    'A 1 -0.40000'])
            self.assertTrue(n.publishers['/receptionist_arm/pointing_done'].sent[-1].data)
            n.destroy_node()

    def test_point_retract_point_again(self):
        mod = load_with_stubs()
        now = [10.0]

        def run(n, seat, retract, until, limit=400):
            for _ in range(limit):
                now[0] += .10
                for key in ('safety_clear', 'base_stationary', 'gripper_empty'):
                    n.set_safety(key, True)
                n.seat_cb(Message(seat))
                n.retract_req = (retract, now[0])
                n.tick()
                if n.phase == until or n.phase == 'FAILED':
                    return

        with patch.object(mod.time, 'monotonic', lambda: now[0]):
            n = mod.ReceptionistArm()
            run(n, False, False, 'WAIT_SEAT')
            self.assertEqual(n.phase, 'WAIT_SEAT', n.error)
            run(n, True, False, 'DONE')
            self.assertEqual(n.phase, 'DONE', n.error)
            self.assertTrue(n.publishers['/receptionist_arm/pointing_done'].sent[-1].data)
            # Seat-facing still true but no retract request: stays DONE.
            run(n, True, False, 'NEVER', limit=20)
            self.assertEqual(n.phase, 'DONE')
            run(n, False, True, 'WAIT_SEAT')
            self.assertEqual(n.phase, 'WAIT_SEAT', n.error)
            self.assertFalse(n.publishers['/receptionist_arm/pointing_done'].sent[-1].data)
            home = [round(v, 2) for v in n.last_q[:5]]
            self.assertEqual(home, [0.06, 0.28, -1.18, 1.24, -1.5])
            # A stale retract request must not trigger anything; a new seat event points again.
            run(n, True, False, 'DONE')
            self.assertEqual(n.phase, 'DONE', n.error)
            sent = [s[len('SIM -> ESP32: '):] for s in n.logger.lines if s.startswith('SIM -> ESP32: ')]
            point = ['A 0 1.06000', 'A 1 -0.35000', 'A 2 0.90000', 'A 3 -1.50000', 'A 4 -0.20000',
                     'A 3 -0.50000', 'A 1 -0.40000']
            retract = ['A 1 -0.35000', 'A 3 -1.50000', 'A 4 -1.50000', 'A 3 1.24000',
                       'A 2 -1.18000', 'A 1 0.28000', 'A 0 0.06000']
            self.assertEqual(sent, ['X', 'H'] + point + retract + point)
            n.destroy_node()


if __name__ == '__main__':
    unittest.main()
