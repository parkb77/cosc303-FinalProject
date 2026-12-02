"""Exercise route ordering and acknowledgement gates without a browser or motors."""
import sys
import time
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
from course import Course, UNITS_PER_CELL
from robot_client import Ticket, RobotClient
from pathfinding import shortest_path, path_to_commands


# FakeRobot
class FakeRobot:

    # setup the values used by this object
    def __init__(self):
        self.calls = []

    # submit
    def submit(self, command, *args):
        t = Ticket(len(self.calls) + 1)
        self.calls.append((command, args, t))
        return t

    # submit movement units and handle turns
    def move(self, n): return self.submit('move', n)

    # submit movement units and handle turns
    def turn(self, d, n): return self.submit('turn', d, n)

    # arm handshake between python and c++
    def arm(self): return self.submit('arm')

    # send stop command
    def stop(self): return self.submit('stop')

    # faul clear command
    def clear_fault(self): return self.submit('clear_fault')

    # set at start facing east, keep counts
    def reset_pose(self): return self.submit('reset_pose')

    # get state to print state of robot
    def get_state(self): return self.submit('get_state')

    # reply
    def reply(self, index=-1, status='completed', state='IDLE', **extra):
        t = self.calls[index][2]
        t._receive(dict(id=t.id, status=status, state=state, **extra))


# ready
def ready(fake):
    c = Course(robot=fake)
    c.stop = (2, 0)
    c.return_to_start = False
    c.calculate()
    c.upload()
    return c


# CourseTests
class CourseTests(unittest.TestCase):

    # check waits for arm and completed move
    def test_waits_for_arm_and_completed_move(self):
        r = FakeRobot()
        c = ready(r)
        c.run()
        self.assertEqual([x[0] for x in r.calls], ['arm'])
        r.reply()
        c.poll()
        self.assertEqual(r.calls[-1][:2], ('move', (1,)))
        self.assertEqual(UNITS_PER_CELL, 1)
        r.reply(status='accepted', state='MOVING', movement_timeout_s=25)
        c.poll()
        self.assertEqual(c.robot_pos, (0, 0))
        self.assertGreater(c.deadline, time.monotonic() + 26)
        r.reply()
        c.poll()
        self.assertEqual(c.robot_pos, (1, 0))
        self.assertEqual([x[0] for x in r.calls], ['arm', 'move', 'move'])

    # check stop ack blocks rerun and late completion
    def test_stop_ack_blocks_rerun_and_late_completion(self):
        r = FakeRobot()
        c = ready(r)
        c.run()
        r.reply()
        c.poll()
        move_index = len(r.calls) - 1
        c.stop_robot()
        self.assertEqual(c.robot_state, 'stopping')
        self.assertFalse(c.enabled()['run'])
        self.assertFalse(c.enabled()['reset'])
        self.assertFalse(c.pose_known)
        r.reply(index=move_index)  # too late to advance the route
        c.poll()
        self.assertEqual(c.robot_pos, (0, 0))
        self.assertEqual(r.calls[-1][0], 'stop')
        r.reply()
        c.poll()
        self.assertEqual(c.robot_state, 'stopped')
        self.assertFalse(c.running)
        self.assertTrue(c.enabled()['reset'])

    # check reset rejection does not teleport or clear fault
    def test_reset_rejection_does_not_teleport_or_clear_fault(self):
        r = FakeRobot()
        c = Course(robot=r)
        c.robot_pos = (3, 2)
        c.pose_known = False
        c.fault = True
        c.reset_robot()
        r.reply(status='rejected', state='FAULT', error='wheel_drop_active')
        c.poll()
        self.assertEqual(c.robot_pos, (3, 2))
        self.assertFalse(c.pose_known)
        self.assertTrue(c.fault)
        self.assertFalse(any(x[0] == 'reset_pose' for x in r.calls))

    # check reset at start waits for both acknowledgements
    def test_reset_at_start_waits_for_both_acknowledgements(self):
        r = FakeRobot()
        c = Course(robot=r)
        c.fault = True
        c.pose_known = False
        self.assertTrue(c.enabled()['reset'])
        c.reset_robot()
        r.reply()
        c.poll()
        self.assertEqual(r.calls[-1][0], 'reset_pose')
        self.assertFalse(c.pose_known)
        r.reply()
        c.poll()
        self.assertTrue(c.pose_known)
        self.assertFalse(c.fault)
        self.assertFalse(c.running)

    # check move failure requests stop and unknown pose
    def test_move_failure_requests_stop_and_unknown_pose(self):
        r = FakeRobot()
        c = ready(r)
        c.run()
        r.reply()
        c.poll()
        r.reply(status='failed', state='FAULT', error='wheel_drop')
        c.poll()
        self.assertEqual(c.robot_state, 'stopping')
        self.assertEqual(r.calls[-1][0], 'stop')
        self.assertFalse(c.pose_known)

    # check stop rejection is unconfirmed
    def test_stop_rejection_is_unconfirmed(self):
        r = FakeRobot()
        c = Course(robot=r)
        c.stop_robot()
        r.reply(status='rejected', error='transport_problem')
        c.poll()
        self.assertEqual(c.robot_state, 'stop_unconfirmed')
        self.assertFalse(c.pose_known)

    # check full mock out and back returns east
    def test_full_mock_out_and_back_returns_east(self):
        with RobotClient() as r:
            c = Course(robot=r)
            c.stop = (2, 1)
            c.calculate()
            c.upload()
            c.run()
            end = time.monotonic() + 12
            while c.running and time.monotonic() < end:
                c.poll()
                time.sleep(.01)
            self.assertEqual(c.robot_state, 'done', c.message)
            self.assertEqual(c.robot_pos, (0, 0))
            self.assertEqual(c.robot_heading, 0)
            state = r.get_state().wait()
            self.assertAlmostEqual(state['pose']['x_m'], 0, delta=.01)
            self.assertAlmostEqual(state['pose']['y_m'], 0, delta=.01)


# PathTests
class PathTests(unittest.TestCase):

    # check obstacle shortest and no path
    def test_obstacle_shortest_and_no_path(self):
        grid = [[0] * 5, [0, 1, 1, 1, 0], [0] * 5]
        p = shortest_path(grid, (0, 1), (4, 1))
        self.assertEqual(len(p) - 1, 6)
        self.assertIsNone(shortest_path([[0, 1, 0]], (0, 0), (2, 0)))
        self.assertIsNone(shortest_path([[1, 0]], (0, 0), (1, 0)))

    # check bad inputs and commands
    def test_bad_inputs_and_commands(self):
        for matrix, start, goal in [([], (0, 0), (0, 0)), ([[0]], (-1, 0), (0, 0)),
                                    ([[0], [0, 0]], (0, 0), (0, 0))]:
            with self.assertRaises(ValueError):
                shortest_path(matrix, start, goal)
        self.assertEqual(path_to_commands([(0, 0), (0, 1), (1, 1)]), (['CC', '1', 'CW', '1'], 0))
        with self.assertRaises(ValueError):
            path_to_commands([(0, 0), (2, 0)])
