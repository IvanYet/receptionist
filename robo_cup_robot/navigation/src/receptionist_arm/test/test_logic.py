from pathlib import Path
from receptionist_arm.logic import (parse_j, load_plan, plan_fingerprint,
                                    check_approval, within_joint_limits)
import json
import tempfile
import unittest

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'pointing_plan.json'


class TestWireAndPlan(unittest.TestCase):
    def test_j2(self):
        assert parse_j('J 2 1.0600 -0.3500 0.9000 -1.5000 -0.2000 0.0400') == (
            2, [1.06, -0.35, 0.9, -1.5, -0.2, 0.04])

    def test_bad_j(self):
        for line in ('J 2 1 2 3', 'J 2 nan 0 0 0 0 0', 'J 9 0 0 0 0 0 0'):
            self.assertIsNone(parse_j(line))

    def test_correct_plan(self):
        plan, steps = load_plan(CONFIG)
        self.assertEqual(steps, [(0, 1.06), (1, -0.35), (2, 0.9),
                                 (3, -1.5), (4, -0.2), (3, -0.5), (1, -0.4)])
        self.assertTrue(within_joint_limits([1.06, -0.4, 0.9, -0.5, -0.2]))
        self.assertFalse(within_joint_limits([1.06, -2.0, 0.9, -0.5, -0.2]))

    def test_live_not_preapproved(self):
        plan, _ = load_plan(CONFIG)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'approval.json'
            p.write_text(json.dumps({'plan_sha256': plan_fingerprint(plan),
                                     'approved': False}), encoding='utf-8')
            with self.assertRaises(ValueError):
                check_approval(p, plan)

    def test_changed_plan_invalidates_approval(self):
        plan, _ = load_plan(CONFIG)
        receipt = {
            'plan_sha256': plan_fingerprint(plan), 'approved': True,
            'physical_clearance_verified': True, 'e_stop_tested': True,
            'homing_clearance_verified': True, 'empty_gripper_verified': True,
            'reviewer': 'technician', 'hardware_version': 'hardware-1'
        }
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'approval.json'
            p.write_text(json.dumps(receipt), encoding='utf-8')
            self.assertEqual(check_approval(p, plan), receipt)
            new_plan = dict(plan)
            new_plan['ready_to_point'] = [{'joint': 3, 'radians': -0.6}]
            with self.assertRaises(ValueError):
                check_approval(p, new_plan)


if __name__ == '__main__':
    unittest.main()
