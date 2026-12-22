#!/usr/bin/env python3
"""Run without ROS: python3 -m unittest discover -s test -v."""
import os
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from interface_instance import InstanceAlreadyRunning, exclusive_interface, lock_address


class InstanceTests(unittest.TestCase):
    def setUp(self):
        # Use test-only domain numbers to avoid acquiring a production lock.
        self.domain = str(1000000 + os.getpid() * 2)
        self.env = patch.dict(os.environ, {'ROS_DOMAIN_ID': self.domain})
        self.env.start()
        self.addCleanup(self.env.stop)

    def test_default_domain_and_canonicalization(self):
        with patch.dict(os.environ, clear=True):
            default = lock_address()
        with patch.dict(os.environ, {'ROS_DOMAIN_ID': '00'}):
            self.assertEqual(default, lock_address())

    def test_duplicate_rejected_and_release(self):
        with exclusive_interface():
            with self.assertRaises(InstanceAlreadyRunning):
                with exclusive_interface():
                    self.fail('duplicate acquired')
        with exclusive_interface():
            pass

    def test_independent_domains(self):
        with exclusive_interface():
            with patch.dict(os.environ, {'ROS_DOMAIN_ID': str(int(self.domain) + 1)}):
                with exclusive_interface():
                    pass

    def test_release_on_exception(self):
        with self.assertRaises(ValueError):
            with exclusive_interface():
                raise ValueError('test failure')
        with exclusive_interface():
            pass

    def test_cross_process_duplicate_and_sigkill_release(self):
        code = ('from interface_instance import exclusive_interface; '
                'import time\nwith exclusive_interface():\n'
                ' print("ready", flush=True)\n time.sleep(60)\n')
        child = subprocess.Popen([sys.executable, '-c', code], cwd=SCRIPTS,
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            self.assertEqual(child.stdout.readline().strip(), 'ready')
            with self.assertRaises(InstanceAlreadyRunning):
                with exclusive_interface():
                    self.fail('cross-process duplicate acquired')
        finally:
            child.kill()
            child.communicate(timeout=5)
        with exclusive_interface():
            pass


if __name__ == '__main__':
    unittest.main()
