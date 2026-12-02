import unittest
from pathlib import Path
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]

class GifTest(unittest.TestCase):
    def test_animation_is_800x480_and_infinite(self):
        for name in ('smile','normal','sleep'):
            with self.subTest(name=name):
                with Image.open(ROOT/'assets'/f'{name}.gif') as im:
                    self.assertEqual(im.size, (800,480))
                    self.assertGreater(im.n_frames, 10)
                    self.assertEqual(im.info.get('loop'), 0)
                    for i in (0, im.n_frames-1):
                        im.seek(i)
                        self.assertGreater(im.info.get('duration', 0), 0)
if __name__=='__main__':
    unittest.main()
