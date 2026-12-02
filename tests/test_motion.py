import math
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'python'))
from robot_client import RobotClient, MotionError


# Integration
class Integration(unittest.TestCase):

    # check move units and reverse
    def test_move_units_and_reverse(self):
        with RobotClient() as r:
            a = r.move(2).wait()
            self.assertAlmostEqual(a['pose']['x_m'], .6604, delta=.002)
            self.assertEqual(a['left_count'], a['left_target'])
            a = r.move(-2).wait()
            self.assertEqual(a['left_count'], 0)
            self.assertAlmostEqual(a['pose']['x_m'], 0, places=8)

    # check turn and route
    def test_turn_and_route(self):
        with RobotClient() as r:
            a = r.turn('CW').wait()
            self.assertGreater(a['left_count'], 0)
            self.assertLess(a['right_count'], 0)
            self.assertAlmostEqual(a['pose']['heading_rad'], -math.pi / 2, delta=.01)
            a = r.move(1).wait()
            self.assertAlmostEqual(a['pose']['y_m'], -.3302, delta=.003)
            a = r.turn('CCW').wait()
            self.assertAlmostEqual(a['pose']['heading_rad'], 0, places=8)

    # check busy query and stop
    def test_busy_query_and_stop(self):
        with RobotClient() as r:
            a = r.move(20)
            self.assertEqual(r.get_state().wait()['state'], 'MOVING')
            with self.assertRaisesRegex(MotionError, 'busy'):
                r.move(1).wait()
            self.assertEqual(r.stop().wait()['state'], 'IDLE')
            with self.assertRaisesRegex(MotionError, 'stopped'):
                a.wait()
            c = r.get_state().wait()['left_count']
            time.sleep(.03)
            self.assertEqual(r.get_state().wait()['left_count'], c)

    # check wheel drop latches and requires clear
    def test_wheel_drop_latches_and_requires_clear(self):
        with RobotClient() as r:
            a = r.move(20)
            self.assertEqual(r.mock('WD', 'L', 1).wait()['state'], 'FAULT')
            with self.assertRaisesRegex(MotionError, 'wheel_drop'):
                a.wait()
            with self.assertRaisesRegex(MotionError, 'wheel_drop_active'):
                r.clear_fault().wait()
            r.stop().wait()
            with self.assertRaisesRegex(MotionError, 'fault_latched'):
                r.move(1).wait()
            r.mock('WD', 'L', 0).wait()
            r.clear_fault().wait()
            self.assertEqual(r.move(0).wait()['state'], 'IDLE')

    # check encoder stall
    def test_encoder_stall(self):
        with RobotClient() as r:
            r.mock('STALL', 'R', 1).wait()
            with self.assertRaisesRegex(MotionError, 'encoder_no_progress'):
                r.move(20).wait()
            r.mock('STALL', 'R', 0).wait()
            r.clear_fault().wait()
            self.assertEqual(r.move(0).wait()['status'], 'completed')

    # check wheel mismatch
    def test_wheel_mismatch(self):
        with RobotClient() as r:
            r.mock('RATE', 'R', 20).wait()
            with self.assertRaisesRegex(MotionError, 'wheel_mismatch'):
                r.move(5).wait()

    # check movement timeout
    def test_movement_timeout(self):
        with tempfile.TemporaryDirectory() as d:
            cfg = Path(d) / 'test.conf'
            cfg.write_text((ROOT / 'config/mock.conf').read_text().replace('timeout_s = 10', 'timeout_s = 0.1'))
            with RobotClient(config=cfg) as r:
                with self.assertRaisesRegex(MotionError, 'movement_timeout'):
                    r.move(1).wait()

    # check wait timeout does not hide late event
    def test_wait_timeout_does_not_hide_late_event(self):
        with RobotClient() as r:
            a = r.move(20)
            with self.assertRaises(TimeoutError):
                a.wait(.001)
            r.stop().wait()
            with self.assertRaises(MotionError):
                a.wait()
            self.assertEqual(r.get_state().wait()['state'], 'IDLE')

    # check python input validation
    def test_python_input_validation(self):
        with RobotClient() as r:
            for x in [True, 1.5, '1', 21]:
                with self.assertRaises(ValueError):
                    r.move(x)
            with self.assertRaises(ValueError):
                r.turn('CC')
            with self.assertRaises(ValueError):
                r.turn('CW', 0)

    # check process death releases waiters
    def test_process_death_releases_waiters(self):
        with RobotClient() as r:
            a = r.move(20)
            r.process.kill()
            with self.assertRaises(RuntimeError):
                a.wait(2)

    # check raw parser and multiple lines
    def test_raw_parser_and_multiple_lines(self):
        data = 'bad\n1 MOVE 1.5\n2 TURN CC 1\n3 MOVE 0\n3 MOVE 1\n4 STOP extra\n5 GET_STATE\n'
        a = subprocess.run([str(ROOT / 'build/motion_api'), '--backend', 'mock', '--config',
                            str(ROOT / 'config/mock.conf')], input=data, text=True,
                           capture_output=True, check=True, timeout=2)
        replies = [json.loads(x) for x in a.stdout.splitlines()]
        self.assertEqual([x['error'] for x in replies],
                         ['invalid_id', 'invalid_move', 'invalid_turn', '', '', 'id_not_increasing', 'invalid_command', ''])
        self.assertEqual(replies[-1]['state'], 'IDLE')

    # check partial input does not block motion
    def test_partial_input_does_not_block_motion(self):
        import select
        p = subprocess.Popen([str(ROOT / 'build/motion_api'), '--backend', 'mock', '--config',
                              str(ROOT / 'config/mock.conf')], stdin=subprocess.PIPE,
                             stdout=subprocess.PIPE, text=True, bufsize=1)

        # read event
        def read_event():
            self.assertTrue(select.select([p.stdout], [], [], 2)[0])
            return json.loads(p.stdout.readline())
        try:
            p.stdin.write('1 MOVE 20\n')
            p.stdin.flush()
            self.assertEqual(read_event()['status'], 'accepted')
            p.stdin.write('2 GET_')
            p.stdin.flush()
            time.sleep(.08)
            p.stdin.write('STATE\n')
            p.stdin.flush()
            self.assertGreater(read_event()['left_count'], 0)
            p.stdin.close()
            a = read_event()
            self.assertEqual(a['status'], 'cancelled')
            self.assertEqual(a['error'], 'input_closed')
            self.assertEqual(p.wait(timeout=2), 0)
        finally:
            if p.poll() is None:
                p.kill()
                p.wait()
            if not p.stdin.closed:
                p.stdin.close()
            p.stdout.close()

    # check extreme geometry is rejected
    def test_extreme_geometry_is_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            c = Path(d) / 'extreme.conf'
            c.write_text('circumference_m=1e-300\n')
            with RobotClient(config=c) as r:
                with self.assertRaisesRegex(MotionError, 'target_out_of_range'):
                    r.move(1).wait()

    # check bad config and hardware mode
    def test_bad_config_and_hardware_mode(self):
        with tempfile.TemporaryDirectory() as d:
            c = Path(d) / 'bad'
            c.write_text('grid_m=-1\n')
            for args in [['--backend', 'hardware', '--config', str(c)],
                         ['--backend', 'mock', '--config', str(c)]]:
                a = subprocess.run([str(ROOT / 'build/motion_api')] + args, capture_output=True, timeout=2)
                self.assertEqual(a.returncode, 2)
                self.assertFalse(a.stdout)


if __name__ == '__main__':
    unittest.main()
