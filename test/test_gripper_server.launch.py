"""Exercise the real action server against simulated gripper position/velocity topics."""
import os
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
import pytest
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from sura_task_priority_actions.action import GripperCommand

ROOT = '/test_gripper'


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('sura_task_priority_actions')
    return launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'gripper.launch.py')),
            launch_arguments={'robot_namespace': 'test_gripper'}.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestGripperServer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('fake_grippers')
        cls.publisher = cls.node.create_publisher(JointState, ROOT + '/joint_states', 10)
        cls.commands = [[], []]
        cls.instance = None

        def command(msg, i):
            cls.commands[i].append(msg.data[0])
            if cls.instance is not None and cls.instance.follow[i]:
                cls.instance.velocity[i] = msg.data[0]

        cls.subscriptions = [cls.node.create_subscription(
            Float64MultiArray,
            f'{ROOT}/alpha/controller/alpha_{side}_gripper_velocity_controller/commands',
            lambda msg, i=i: command(msg, i), 10)
            for i, side in enumerate(('left', 'right'))]
        cls.client = ActionClient(cls.node, GripperCommand, ROOT + '/manipulation/gripper_command')
        cls.state_client = cls.node.create_client(GetState, '/gripper_action_server/get_state')
        cls.change_client = cls.node.create_client(ChangeState, '/gripper_action_server/change_state')
        if not cls.state_client.wait_for_service(timeout_sec=15.0):
            raise AssertionError('Lifecycle node unavailable')
        if not cls.client.wait_for_server(timeout_sec=15.0):
            raise AssertionError('Gripper action unavailable')

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait(self, predicate, timeout=5.0):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
        self.assertTrue(predicate(), 'Timed out waiting for ROS condition')

    def future(self, future, timeout=5.0):
        self.wait(future.done, timeout)
        return future.result()

    def pump(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def setUp(self):
        self.handle = None
        self.positions = [0.0075, 0.0075]
        self.velocity = [0.0, 0.0]
        self.follow = [False, False]
        type(self).instance = self
        self.publish_enabled = True
        self.frozen_stamp = None
        self.invalid = False
        self.timer = self.node.create_timer(0.02, self.publish_state)
        self.wait(lambda: self.publisher.get_subscription_count() > 0)

        def active():
            result = self.future(self.state_client.call_async(GetState.Request()))
            return result.current_state.id == State.PRIMARY_STATE_ACTIVE

        self.wait(active, 15.0)
        self.pump(0.15)
        self.commands[0].clear()
        self.commands[1].clear()
        self.feedback = []

    def tearDown(self):
        if self.handle and self.handle.accepted:
            self.future(self.handle.cancel_goal_async())
            self.future(self.handle.get_result_async())
        self.node.destroy_timer(self.timer)
        self.pump(0.05)
        type(self).instance = None

    def publish_state(self):
        if not self.publish_enabled:
            return
        self.positions = [max(0.0, min(0.015, p + v * 0.02))
                          for p, v in zip(self.positions, self.velocity)]
        msg = JointState()
        msg.header.stamp = self.frozen_stamp or self.node.get_clock().now().to_msg()
        msg.name = [f'test_gripper/alpha_{side}/axis_a' for side in ('left', 'right')]
        msg.position = [float('nan'), float('nan')] if self.invalid else self.positions
        self.publisher.publish(msg)

    def goal(self, **overrides):
        g = GripperCommand.Goal()
        for key, value in dict(
                arm='right', command='close', speed=0.005,
                min_position=0.0, max_position=0.015, position_tolerance=0.0001,
                movement_threshold=0.00005, stall_time_sec=0.3, timeout_sec=4.0).items():
            setattr(g, key, value)
        for key, value in overrides.items():
            setattr(g, key, value)
        handle = self.future(self.client.send_goal_async(
            g, feedback_callback=lambda msg: self.feedback.append(msg.feedback)))
        return handle

    def start(self, **overrides):
        self.handle_goal_arm = overrides.get('arm', 'right')
        self.handle = self.goal(**overrides)
        self.assertTrue(self.handle.accepted)
        return self.handle

    def result(self):
        result = self.future(self.handle.get_result_async())
        self.pump(0.05)
        side = 0 if self.handle_goal_arm == 'left' else 1
        self.assertEqual(self.commands[side][-1], 0.0)
        return result

    def test_limits_both_arms_and_directions(self):
        for side, arm in enumerate(('left', 'right')):
            for command, sign in (('open', 1.0), ('close', -1.0)):
                with self.subTest(arm=arm, command=command):
                    self.positions = [0.0075, 0.0075]
                    self.velocity = [0.0, 0.0]
                    self.follow = [False, False]
                    self.follow[side] = True
                    self.pump(0.06)
                    self.commands[0].clear()
                    self.commands[1].clear()
                    self.start(arm=arm, command=command)
                    result = self.result()
                    self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
                    self.assertTrue(result.result.limit_reached)
                    self.assertFalse(result.result.stalled)
                    self.assertTrue(any(v * sign > 0 for v in self.commands[side]))
                    self.assertEqual(self.commands[1 - side], [])
        self.assertTrue(self.feedback)

    def test_stall_both_directions(self):
        for command in ('open', 'close'):
            with self.subTest(command=command):
                started = time.monotonic()
                self.start(command=command)
                result = self.result()
                self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
                self.assertTrue(result.result.stalled)
                self.assertFalse(result.result.limit_reached)
                self.assertGreaterEqual(time.monotonic() - started, 0.6)

    def test_slow_accumulated_movement_is_not_a_stall(self):
        self.follow[1] = True
        # Per-sample displacement is below the threshold, but travel across
        # the stationary interval exceeds it and must reset the monitor.
        self.start(speed=0.001, movement_threshold=0.00005, timeout_sec=1.1)
        result = self.result()
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('timeout', result.result.message)
        self.assertFalse(result.result.stalled)

    def test_contact_after_initial_motion(self):
        self.follow[1] = True
        self.start()
        self.wait(lambda: self.positions[1] < 0.006)
        # Simulate contact: fresh feedback continues but the position stops.
        self.follow[1] = False
        self.velocity[1] = 0.0
        result = self.result()
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.stalled)
        self.assertGreater(result.result.final_position, 0.0)

    def test_already_at_limit_sends_only_zero(self):
        self.positions[1] = 0.0
        self.pump(0.06)
        self.handle_goal_arm = 'right'
        self.start()
        self.assertTrue(self.result().result.limit_reached)
        self.assertTrue(all(v == 0 for v in self.commands[1]))

    def test_cancel_stops(self):
        self.handle_goal_arm = 'right'
        self.start(stall_time_sec=2.0)
        self.wait(lambda: any(v < 0 for v in self.commands[1]))
        self.assertTrue(self.future(self.handle.cancel_goal_async()).goals_canceling)
        self.assertEqual(self.result().status, GoalStatus.STATUS_CANCELED)

    def test_timeout_stops(self):
        self.handle_goal_arm = 'right'
        self.start(timeout_sec=0.15)
        result = self.result()
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('timeout', result.result.message)

    def test_lost_state_is_failure_not_contact(self):
        self.handle_goal_arm = 'right'
        self.start(stall_time_sec=2.0)
        self.publish_enabled = False
        result = self.result()
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.stalled)

    def test_replayed_samples_do_not_establish_stall(self):
        self.handle_goal_arm = 'right'
        self.start(stall_time_sec=0.3)
        self.frozen_stamp = self.node.get_clock().now().to_msg()
        result = self.result()
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.stalled)

    def test_invalid_samples_stop(self):
        self.handle_goal_arm = 'right'
        self.start()
        self.invalid = True
        self.assertEqual(self.result().status, GoalStatus.STATUS_ABORTED)

    def test_validation_and_exclusivity(self):
        for values in ({'arm': 'bad'}, {'command': 'bad'}, {'speed': 0.0},
                       {'speed': 1.0}, {'speed': float('nan')}, {'min_position': -1.0},
                       {'max_position': 1.0}, {'position_tolerance': 0.01},
                       {'movement_threshold': 0.0}, {'stall_time_sec': -1.0},
                       {'timeout_sec': float('inf')}):
            self.assertFalse(self.goal(**values).accepted, values)
        self.start(stall_time_sec=2.0)
        self.assertFalse(self.goal(arm='left').accepted)

    def test_deactivation_stops_and_rejects_goals(self):
        self.handle_goal_arm = 'right'
        self.start(stall_time_sec=2.0)
        request = ChangeState.Request()
        request.transition.id = Transition.TRANSITION_DEACTIVATE
        try:
            self.assertTrue(self.future(self.change_client.call_async(request)).success)
            self.assertEqual(self.result().status, GoalStatus.STATUS_ABORTED)
            self.assertFalse(self.goal().accepted)
        finally:
            request.transition.id = Transition.TRANSITION_ACTIVATE
            self.assertTrue(self.future(self.change_client.call_async(request)).success)
