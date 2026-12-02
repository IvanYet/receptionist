import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from weiheng_face_bridge.tk_renderer import load_position, save_position, position_file


class ScreenPositionTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.env = patch.dict(os.environ, {'XDG_CONFIG_HOME': self.tmp.name})
        self.env.start()

    def tearDown(self):
        self.env.stop()
        self.tmp.cleanup()

    def test_missing_position_starts_in_manual_mode(self):
        self.assertIsNone(load_position())

    def test_calibration_round_trip(self):
        save_position(1980, 30)
        self.assertEqual(load_position(), (1980, 30))
        self.assertTrue(position_file().is_file())

    def test_corrupt_config_is_nonfatal(self):
        p = position_file()
        p.parent.mkdir(parents=True)
        p.write_text('{bad json', encoding='utf-8')
        self.assertIsNone(load_position())

    def test_out_of_bounds_coordinates_are_rejected(self):
        p=position_file()
        p.parent.mkdir(parents=True)
        p.write_text(json.dumps({'x': 100000, 'y': 0}),encoding='utf-8')
        self.assertIsNone(load_position())


if __name__ == '__main__':
    unittest.main()
