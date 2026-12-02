import sys
import unittest
import subprocess
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'python'))
from robot_client import RobotClient, MotionError


# ProtocolV2
class ProtocolV2(unittest.TestCase):

    # check reset pose and arm
    def test_reset_pose_and_arm(self):
        with RobotClient() as r:
            r.move(1).wait()
            self.assertTrue(r.arm().wait()['armed'])
            a = r.reset_pose().wait()
            self.assertEqual(a['pose'], dict(x_m=0, y_m=0, heading_rad=0))
            self.assertFalse(a['armed'])
            self.assertGreater(a['left_count'], 0)  # pose reset is not an encoder counter reset
            r.move(20)
            with self.assertRaisesRegex(MotionError, 'busy'):
                r.reset_pose().wait()
            r.stop().wait()

    # check hardware enable requires explicit encoder verification
    def test_hardware_enable_requires_explicit_encoder_verification(self):
        with self.assertRaises(ValueError):
            RobotClient(backend='gpio', allow_motion=True)
        p = subprocess.run([str(ROOT / 'build/motion_api'), '--backend', 'gpio',
                            '--enable-motors'], capture_output=True, timeout=2)
        self.assertEqual(p.returncode, 2)
        self.assertIn(b'motors_require_verified_encoder_inputs', p.stderr)

    # check fault blocks arm
    def test_fault_blocks_arm(self):
        with RobotClient() as r:
            r.mock('WD', 'L', 1).wait()
            with self.assertRaisesRegex(MotionError, 'fault_latched'):
                r.arm().wait()
