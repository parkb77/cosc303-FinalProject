import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'python'))
from robot_client import RobotClient


# CcwCalibrationTests
class CcwCalibrationTests(unittest.TestCase):

    # client
    def client(self, folder, scale):
        config = Path(folder) / 'ccw.conf'
        config.write_text('ccw_turn_scale = %s\n' % scale)
        return RobotClient(config=config)

    # check default keeps symmetric turn targets
    def test_default_keeps_symmetric_turn_targets(self):
        with RobotClient() as r:
            cw = r.turn('CW').wait()
            ccw = r.turn('CCW').wait()
            self.assertEqual(abs(cw['left_target']), abs(ccw['left_target']))
            self.assertAlmostEqual(ccw['ccw_turn_scale'], 1)

    # check only ccw target changes and pose uses calibrated model
    def test_only_ccw_target_changes_and_pose_uses_calibrated_model(self):
        with RobotClient() as r:
            move_base = r.move(1).wait()
            cw_base = r.turn('CW').wait()
        with tempfile.TemporaryDirectory() as folder:
            with self.client(folder, 90 / 82.5) as r:
                cw = r.turn('CW').wait()
                ccw = r.turn('CCW').wait()
                self.assertEqual(cw['left_target'], cw_base['left_target'])
                self.assertEqual(cw['right_target'], cw_base['right_target'])
                self.assertGreater(abs(ccw['left_target']), abs(cw['left_target']))
                self.assertAlmostEqual(abs(ccw['left_target']) / abs(cw['left_target']),
                                       90 / 82.5, delta=.01)
                self.assertLess(ccw['left_target'], 0)
                self.assertGreater(ccw['right_target'], 0)
                self.assertAlmostEqual(ccw['pose']['heading_rad'], 0, delta=.015)
                straight = r.move(1).wait()
                self.assertEqual(straight['left_target'], move_base['left_target'])
                self.assertEqual(straight['right_target'], move_base['right_target'])
                self.assertAlmostEqual(straight['odometry_track_m'], cw['odometry_track_m'])

    # check four quarter turns close estimated heading
    def test_four_quarter_turns_close_estimated_heading(self):
        with tempfile.TemporaryDirectory() as folder:
            with self.client(folder, 90 / 82.5) as r:
                for _ in range(4):
                    result = r.turn('CCW').wait()
                self.assertAlmostEqual(result['pose']['heading_rad'], 0, delta=.03)
                r.reset_pose().wait()
                half = r.turn('CCW', 2).wait()
                self.assertAlmostEqual(abs(half['pose']['heading_rad']), math.pi, delta=.015)

    # check invalid calibration is rejected before startup
    def test_invalid_calibration_is_rejected_before_startup(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'invalid.conf'
            for value in ('0', '.79', '1.26', 'nan', 'inf'):
                with self.subTest(value=value):
                    path.write_text('ccw_turn_scale = %s\n' % value)
                    result = subprocess.run([str(ROOT / 'build/motion_api'), '--config', str(path)],
                                            input='', text=True, capture_output=True, timeout=2)
                    self.assertEqual(result.returncode, 2)
                    self.assertEqual(result.stdout, '')
