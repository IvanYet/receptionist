"""End-to-end SIGINT/SIGTERM Tk GUI tests; require an X desktop or xvfb-run."""
import os
import signal
import subprocess
import sys
import time
import unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]

@unittest.skipUnless(os.getenv('DISPLAY'), 'Run with DISPLAY set or xvfb-run -a')
class FastSignalShutdownTest(unittest.TestCase):
    def test_preview_sigint_closes_under_two_seconds(self):
        self._check(signal.SIGINT)
    def test_preview_sigterm_closes_under_two_seconds(self):
        self._check(signal.SIGTERM)
    def _check(self, signum):
        command=[os.environ.get('FACE_PYTHON', '/usr/bin/python3'),' -u'.strip(),'-m','weiheng_face_bridge.face_node',
                 '--preview','--backend','tk','--expression','smile','--windowed']
        p=subprocess.Popen(command,cwd=ROOT,stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT,text=True)
        try:
            time.sleep(1.0)
            self.assertIsNone(p.poll(),'Tk process quit prematurely')
            t=time.monotonic()
            p.send_signal(signum)
            out,_=p.communicate(timeout=2.0)
            self.assertLess(time.monotonic()-t,2.0)
            self.assertEqual(p.returncode,0,out)
            self.assertIn('[face] Closing face window',out)
        finally:
            if p.poll() is None:
                p.kill();p.communicate()
