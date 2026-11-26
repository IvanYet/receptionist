"""Recovery tests: startup J3 permits a single guarded automatic R, second J3 latches failure.

The real motor controller is NEVER connected in these tests.
"""
import time
import unittest
from unittest.mock import patch
from test_simulated_node import load_with_stubs, Message

class TestRecovery(unittest.TestCase):
    @staticmethod
    def supplies(node):
        for key in ('safety_clear','base_stationary','gripper_empty'):
            node.set_safety(key,True)

    @staticmethod
    def commands(node):
        return [s.replace('SIM -> ESP32: ', '') for s in node.logger.lines
                if s.startswith('SIM -> ESP32: ')]

    def test_x_before_h(self):
        mod=load_with_stubs()
        current=[10.0]
        with patch.object(mod.time,'monotonic',lambda:current[0]):
            n=mod.ReceptionistArm()
            self.supplies(n)
            n.tick()
            self.assertEqual(n.phase,'STOPPING_PRE_HOME')
            self.assertEqual(self.commands(n),['X'])
            current[0]+=.1
            n.tick()
            self.assertEqual(n.phase,'HOMING')
            self.assertEqual(self.commands(n),['X','H'])

    def test_initial_j3_auto_r_then_x_h(self):
        mod=load_with_stubs()
        current=[20.0]
        with patch.object(mod.time,'monotonic',lambda:current[0]):
            n=mod.ReceptionistArm()
            n.line_received('J 3 0 0 0 0 0 0')
            self.assertEqual(n.phase,'FAULT_HOLD')
            n.tick()  # No publisher safety; cannot auto-reset yet.
            self.assertNotIn('R',self.commands(n))
            self.supplies(n)
            current[0]+=.1; n.tick()
            self.assertEqual(n.phase,'RESETTING')
            self.assertEqual(self.commands(n),['R'])
            self.assertTrue(n.startup_auto_reset_consumed)
            current[0]+=.1; self.supplies(n); n.tick()
            self.assertEqual(n.phase,'WAIT_SAFETY')
            current[0]+=.1; self.supplies(n); n.tick()
            self.assertEqual(n.phase,'STOPPING_PRE_HOME')
            current[0]+=.1; self.supplies(n); n.tick()
            self.assertEqual(n.phase,'HOMING')
            self.assertEqual(self.commands(n),['R','X','H'])

    def test_second_j3_stops_without_second_r(self):
        mod=load_with_stubs()
        current=[25.0]
        with patch.object(mod.time,'monotonic',lambda:current[0]):
            n=mod.ReceptionistArm(); self.supplies(n)
            n.line_received('J 3 0 0 0 0 0 0')
            current[0]+=.1; n.tick()   # R first startup J3
            current[0]+=.1; self.supplies(n); n.tick()  # WAIT_SAFETY
            current[0]+=.1; self.supplies(n); n.tick()  # X
            current[0]+=.1; self.supplies(n); n.tick()  # H
            n.line_received('J 3 0 0 0 0 0 0')  # second fault after H
            self.assertEqual(n.phase,'FAILED')
            self.assertEqual(self.commands(n).count('R'),1)
            self.assertFalse(n.publishers['/receptionist_arm/pointing_done'].sent[-1].data)

    def test_startup_j3_full_auto_sequence_to_point_done(self):
        mod=load_with_stubs()
        current=[70.0]
        with patch.object(mod.time,'monotonic',lambda:current[0]):
            n=mod.ReceptionistArm()
            n.line_received('J 3 0 0 0 0 0 0')
            for k in range(380):
                current[0]+=.1
                self.supplies(n)
                n.seat_cb(Message(True))
                n.tick()
                if n.phase=='DONE':break
            self.assertEqual(n.phase,'DONE',n.error)
            self.assertEqual(self.commands(n), [
                'R','X','H','A 0 1.06000','A 1 -0.35000','A 2 0.90000',
                'A 3 -1.50000','A 4 -0.20000','A 3 -0.50000','A 1 -0.40000'])
            self.assertTrue(n.publishers['/receptionist_arm/pointing_done'].sent[-1].data)

    def test_j3_during_homing_without_initial_j3_never_auto_r(self):
        mod=load_with_stubs()
        current=[30.0]
        with patch.object(mod.time,'monotonic',lambda:current[0]):
            n=mod.ReceptionistArm(); self.supplies(n)
            n.tick(); current[0]+=.1; n.tick()
            self.assertEqual(n.phase,'HOMING')
            n.line_received('J 3 0 0 0 0 0 0')
            self.assertEqual(n.phase,'FAILED')
            self.assertNotIn('R',self.commands(n))

    def test_old_j3_frames_are_not_multiple_events(self):
        mod=load_with_stubs()
        current=[40.0]
        with patch.object(mod.time,'monotonic',lambda:current[0]):
            n=mod.ReceptionistArm()
            n.line_received('J 3 0 0 0 0 0 0')
            n.line_received('J 3 0 0 0 0 0 0')
            self.assertEqual(n.phase,'FAULT_HOLD')
            self.assertEqual(n.fault_count,1)
            self.supplies(n); n.tick()
            self.assertEqual(self.commands(n),['R'])

    def test_x_timeout_prevents_h(self):
        mod=load_with_stubs()
        current=[45.0]
        with patch.object(mod.time,'monotonic',lambda:current[0]):
            n=mod.ReceptionistArm()
            self.supplies(n)
            n.tick()
            self.assertEqual(n.phase,'STOPPING_PRE_HOME')
            n.stop_ack_at = None  # Simulate missing firmware I stopped acknowledgment
            current[0]+=4.0
            self.supplies(n)
            n.tick()
            self.assertEqual(n.phase,'FAILED')
            self.assertNotIn('H', self.commands(n))

    def test_j2_startup_skips_x_h(self):
        mod=load_with_stubs()
        current=[46.0]
        with patch.object(mod.time,'monotonic',lambda:current[0]):
            n=mod.ReceptionistArm()
            self.supplies(n)
            n.fw_state=2
            n.last_q=[1.06,-.35,.9,-1.5,-.2,.04]
            n.tick()
            self.assertEqual(n.phase,'WAIT_SEAT')
            self.assertNotIn('X',self.commands(n))
            self.assertNotIn('H',self.commands(n))

    def test_reset_timeout_stops_without_retry(self):
        mod=load_with_stubs()
        current=[47.0]
        with patch.object(mod.time,'monotonic',lambda:current[0]):
            n=mod.ReceptionistArm(); self.supplies(n)
            n.line_received('J 3 0 0 0 0 0 0')
            n.tick()
            self.assertEqual(n.phase,'RESETTING')
            n.reset_ack_at=None
            current[0]+=5.1; self.supplies(n); n.tick()
            self.assertEqual(n.phase,'FAILED')
            self.assertEqual(self.commands(n).count('R'),1)

    def test_j3_after_normal_j2_is_not_startup_eligible(self):
        mod=load_with_stubs()
        current=[50.0]
        with patch.object(mod.time,'monotonic',lambda:current[0]):
            n=mod.ReceptionistArm(); self.supplies(n)
            n.fw_state=2; n.last_q=[1.06,-.35,.9,-1.5,-.2,.04]
            n.tick()
            self.assertEqual(n.phase,'WAIT_SEAT')
            n.line_received('J 3 0 0 0 0 0 0')
            self.assertEqual(n.phase,'FAILED')
            self.assertNotIn('R',self.commands(n))

if __name__=='__main__': unittest.main()
