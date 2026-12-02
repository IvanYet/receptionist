import unittest
from weiheng_face_bridge.state_machine import FaceStateMachine

class LifecycleTest(unittest.TestCase):
    def test_boots_idle(self):
        self.assertEqual(FaceStateMachine().expression, 'sleep')

    def test_receptionist_sequence_and_idle(self):
        s=FaceStateMachine()
        self.assertTrue(s.on_task_event('start:receptionist')[0]); self.assertEqual(s.expression,'smile')
        self.assertTrue(s.on_expression('normal')[0]); self.assertEqual(s.expression,'normal')
        self.assertTrue(s.on_expression('smile')[0]); self.assertEqual(s.expression,'smile')
        self.assertTrue(s.on_task_event('complete:receptionist')[0]); self.assertEqual(s.expression,'sleep')
        self.assertIsNone(s.active_task)

    def test_stale_expression_cannot_wake_idle(self):
        s=FaceStateMachine()
        s.on_task_event('start:restaurant'); s.on_expression('normal')
        s.on_task_event('complete:restaurant')
        self.assertFalse(s.on_expression('normal')[0])
        self.assertFalse(s.on_expression('smile')[0])
        self.assertEqual(s.expression, 'sleep')
        s.on_task_event('start:help_me_carry')
        self.assertTrue(s.on_expression('smile')[0])
        self.assertEqual(s.expression, 'smile')

    def test_abort_cancel_fail_go_idle(self):
        for reason in ('abort','cancel','fail'):
            with self.subTest(reason=reason):
                s=FaceStateMachine(); s.on_task_event('start:receptionist')
                self.assertTrue(s.on_task_event(f'{reason}:receptionist')[0])
                self.assertEqual(s.expression,'sleep')

    def test_stale_finish_does_not_terminate_new_task(self):
        s=FaceStateMachine()
        s.on_task_event('start:receptionist'); s.on_task_event('start:restaurant')
        self.assertFalse(s.on_task_event('complete:receptionist')[0])
        self.assertEqual(s.active_task,'restaurant'); self.assertEqual(s.expression,'smile')

    def test_duplicate_completion_ignored(self):
        s=FaceStateMachine(); s.on_task_event('start:restaurant')
        self.assertTrue(s.on_task_event('complete:restaurant')[0])
        self.assertFalse(s.on_task_event('complete:restaurant')[0])
        self.assertEqual(s.expression,'sleep')

    def test_manual_demo_without_task_events(self):
        s=FaceStateMachine()
        self.assertTrue(s.on_expression('normal')[0])
        self.assertTrue(s.on_expression('smile')[0])
        self.assertTrue(s.on_expression('idle')[0]); self.assertEqual(s.expression,'sleep')

if __name__=='__main__': unittest.main()
