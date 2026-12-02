import unittest
from weiheng_face_bridge.protocol import (
    FACE_TOPIC, TASK_EVENT_TOPIC, normalize_expression, parse_task_event)

class ProtocolTest(unittest.TestCase):
    def test_topics(self):
        self.assertEqual(FACE_TOPIC, '/robot/face/expression')
        self.assertEqual(TASK_EVENT_TOPIC, '/robot/face/task_event')

    def test_expressions(self):
        for s in ('smile', 'normal', 'sleep'):
            self.assertEqual(normalize_expression(s), s)
        self.assertEqual(normalize_expression(' IDLE '), 'sleep')
        self.assertEqual(normalize_expression('loading'), 'normal')
        self.assertEqual(normalize_expression('happy'), 'smile')
        for invalid in ('none', '', None, 2):
            self.assertIsNone(normalize_expression(invalid))

    def test_events(self):
        self.assertEqual(parse_task_event('complete:receptionist'), ('complete','receptionist'))
        self.assertEqual(parse_task_event(' START:HELP_ME_CARRY '), ('start','help_me_carry'))
        for invalid in ('complete', 'done:receptionist', 'start:arm', 'start:', '', None, 3):
            self.assertIsNone(parse_task_event(invalid))

if __name__ == '__main__':
    unittest.main()
