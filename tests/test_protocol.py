"""Small checks for reset, arming, and the mock-only executable."""
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'python'))
from robot_client import RobotClient, MotionError


class ProtocolTests(unittest.TestCase):
    def test_reset_pose_keeps_counts_and_clears_arm(self):
        with RobotClient() as robot:
            robot.move(1).wait()
            self.assertTrue(robot.arm().wait()['armed'])
            state = robot.reset_pose().wait()
            self.assertEqual(state['pose'], dict(x_m=0, y_m=0, heading_rad=0))
            self.assertFalse(state['armed'])
            self.assertGreater(state['left_count'], 0)
            robot.move(20)
            with self.assertRaisesRegex(MotionError, 'busy'):
                robot.reset_pose().wait()
            robot.stop().wait()

    def test_fault_blocks_arm(self):
        with RobotClient() as robot:
            robot.mock('WD', 'L', 1).wait()
            with self.assertRaisesRegex(MotionError, 'fault_latched'):
                robot.arm().wait()

    def test_only_mock_backend(self):
        with self.assertRaises(ValueError):
            RobotClient(backend='other')
        result = subprocess.run(
            [str(ROOT / 'build/motion_api'), '--backend', 'other'],
            capture_output=True, text=True, timeout=2,
        )
        self.assertEqual(result.returncode, 2)
        self.assertIn('only_mock_backend_available', result.stderr)
