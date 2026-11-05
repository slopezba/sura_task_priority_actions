"""Exercise capture, both arms, force sign, cancellation and TF outage without Stonefish."""
import math
import os
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, WrenchStamped
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from sura_task_priority_actions.action import EstimateNetWrench
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('sura_task_priority_actions')
    return launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                share, 'launch', 'estimate_net_wrench.launch.py')),
            launch_arguments={
                'robot_namespace': 'test_estimator',
                'params_file': os.path.join(os.path.dirname(__file__), 'estimate_net_wrench_test.yaml'),
            }.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestEstimateNetWrench(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('estimator_test_tf')
        cls.broadcaster = TransformBroadcaster(cls.node)
        cls.static_broadcaster = StaticTransformBroadcaster(cls.node)
        mounts = []
        for side in ('left', 'right'):
            tf = TransformStamped()
            tf.header.stamp = cls.node.get_clock().now().to_msg()
            tf.header.frame_id = f'test_estimator/alpha_{side}/ee_base_link'
            tf.child_frame_id = f'test_estimator/alpha_{side}/standard_jaws_tool'
            tf.transform.translation.z = 0.04
            tf.transform.rotation.y = math.sin(-1.571 / 2)
            tf.transform.rotation.w = math.cos(-1.571 / 2)
            mounts.append(tf)
        cls.static_broadcaster.sendTransform(mounts)
        cls.client = ActionClient(cls.node, EstimateNetWrench,
                                  '/test_estimator/manipulation/estimate_net_wrench')
        cls.state = cls.node.create_client(GetState, '/estimate_net_wrench_action_server/get_state')
        cls.change = cls.node.create_client(ChangeState, '/estimate_net_wrench_action_server/change_state')
        cls.parameters = AsyncParameterClient(cls.node, '/estimate_net_wrench_action_server')
        if not cls.state.wait_for_service(timeout_sec=15):
            raise AssertionError('Lifecycle service unavailable')
        if not cls.client.wait_for_server(timeout_sec=15):
            raise AssertionError('Estimation action unavailable')

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait(self, predicate, timeout=6):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
        self.assertTrue(predicate(), 'ROS condition timed out')

    def future(self, future):
        self.wait(future.done)
        return future.result()

    def pump(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def setUp(self):
        self.handle = None
        self.positions = {'left': -0.2, 'right': 0.2}
        self.heights = {'left': 0.0, 'right': 0.0}
        self.publish_enabled = True
        self.feedback = []
        self.messages = []
        self.timer = self.node.create_timer(0.02, self.publish_tf)
        self.subscription = self.node.create_subscription(
            WrenchStamped, '/test_estimator/manipulation/estimated_net_wrench/right',
            self.messages.append, 10)
        self.wait(lambda: self.future(self.state.call_async(GetState.Request())).current_state.id
                  == State.PRIMARY_STATE_ACTIVE)
        self.pump(0.4)

    def tearDown(self):
        if self.handle and self.handle.accepted:
            self.future(self.handle.cancel_goal_async())
            self.future(self.handle.get_result_async())
        self.node.destroy_timer(self.timer)
        self.node.destroy_subscription(self.subscription)

    def publish_tf(self):
        if not self.publish_enabled:
            return
        for side, x in self.positions.items():
            tf = TransformStamped()
            tf.header.stamp = self.node.get_clock().now().to_msg()
            tf.header.frame_id = 'world_ned'
            tf.child_frame_id = f'test_estimator/alpha_{side}/ee_base_link'
            tf.transform.translation.x = x
            tf.transform.translation.z = self.heights[side]
            tf.transform.rotation.w = 1.0
            self.broadcaster.sendTransform(tf)

    def goal(self, arm='right', duration=0.0):
        goal = EstimateNetWrench.Goal()
        goal.arm = arm
        goal.duration_sec = duration
        return self.future(self.client.send_goal_async(
            goal, feedback_callback=lambda msg: self.feedback.append(msg.feedback)))

    def select_model(self, model):
        def transition(value):
            request = ChangeState.Request()
            request.transition.id = value
            self.assertTrue(self.future(self.change.call_async(request)).success)

        transition(Transition.TRANSITION_DEACTIVATE)
        transition(Transition.TRANSITION_CLEANUP)
        results = self.future(self.parameters.set_parameters([Parameter('force_model', value=model)]))
        self.assertTrue(all(result.successful for result in results.results))
        transition(Transition.TRANSITION_CONFIGURE)
        transition(Transition.TRANSITION_ACTIVATE)
        self.assertTrue(self.client.wait_for_server(timeout_sec=5))
        self.pump(0.4)

    def test_calibrated_pull_matches_sensor_points_and_deadband(self):
        self.select_model('calibrated_pull')
        try:
            self.handle = self.goal()
            self.assertTrue(self.handle.accepted)
            self.wait(lambda: len(self.feedback) > 1)
            initial = self.positions['right']
            for displacement, expected in ((0.0, 0.0), (0.05, 0.0), (0.2, 4.9),
                                           (0.4, 10.6), (0.6, 21.9), (0.0, 0.0)):
                self.positions['right'] = initial + displacement
                self.wait(lambda: bool(self.feedback) and
                          abs(self.feedback[-1].displacement.x - displacement) < 1e-6 and
                          abs(self.feedback[-1].predicted_wrench.wrench.force.x - expected) < 1e-6)
                self.assertAlmostEqual(self.feedback[-1].predicted_wrench.wrench.force.y, 0)
                self.assertAlmostEqual(self.feedback[-1].predicted_wrench.wrench.force.z, 0)
                self.assertEqual(self.feedback[-1].predicted_wrench.header.frame_id,
                                 'test_estimator/alpha_right/ee_base_link')
                self.assertAlmostEqual(self.feedback[-1].predicted_wrench.wrench.torque.y,
                                       0.04 * expected)
            self.future(self.handle.cancel_goal_async())
            result = self.future(self.handle.get_result_async())
            self.assertEqual(result.status, GoalStatus.STATUS_CANCELED)
            self.handle = None
        finally:
            if self.handle:
                self.future(self.handle.cancel_goal_async())
                self.future(self.handle.get_result_async())
                self.handle = None
            self.select_model('physics')

    def test_sensor_convention_gives_negative_z_for_negative_z_pull(self):
        self.select_model('calibrated_pull')
        try:
            self.handle = self.goal()
            self.assertTrue(self.handle.accepted)
            self.wait(lambda: len(self.feedback) > 1)
            self.heights['right'] = -0.2
            self.wait(lambda: bool(self.feedback) and
                      abs(self.feedback[-1].displacement.z + 0.2) < 1e-6 and
                      abs(self.feedback[-1].predicted_wrench.wrench.force.z + 4.9) < 1e-6)
            self.assertEqual(self.feedback[-1].predicted_wrench.header.frame_id,
                             'test_estimator/alpha_right/ee_base_link')
            self.assertAlmostEqual(self.feedback[-1].predicted_wrench.wrench.force.x, 0)
            self.assertAlmostEqual(self.feedback[-1].predicted_wrench.wrench.force.y, 0)
        finally:
            if self.handle:
                self.future(self.handle.cancel_goal_async())
                self.future(self.handle.get_result_async())
                self.handle = None
            self.select_model('physics')

    def test_capture_pull_cancel_and_recapture_left(self):
        self.handle = self.goal()
        self.assertTrue(self.handle.accepted)
        self.wait(lambda: len(self.feedback) > 2 and len(self.messages) > 0)
        initial = self.feedback[-1]
        self.assertAlmostEqual(initial.grasp_pose.pose.position.x, 0.2)
        self.assertAlmostEqual(initial.predicted_wrench.wrench.force.x, 0.0)
        self.assertAlmostEqual(initial.predicted_wrench.wrench.force.y, 0.0)
        self.assertAlmostEqual(initial.predicted_wrench.wrench.force.z, 0.0)
        self.assertAlmostEqual(initial.predicted_wrench.wrench.torque.x, 0.0)
        self.assertAlmostEqual(initial.predicted_wrench.wrench.torque.y, 0.0)
        self.assertAlmostEqual(initial.predicted_wrench.wrench.torque.z, 0.0)
        self.assertFalse(self.goal('left').accepted)  # Reject concurrent references.
        self.positions['right'] += 0.4
        self.wait(lambda: any(f.displacement.x > 0.39 and
                             f.predicted_wrench.wrench.force.x > 0.01 for f in self.feedback))
        self.assertAlmostEqual(self.feedback[-1].grasp_pose.pose.position.x, 0.2)
        self.future(self.handle.cancel_goal_async())
        result = self.future(self.handle.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_CANCELED)
        self.handle = None
        self.feedback.clear()
        self.handle = self.goal('left', duration=0.2)
        result = self.future(self.handle.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.success)
        self.assertAlmostEqual(result.result.grasp_pose.pose.position.x, -0.2)
        self.assertAlmostEqual(result.result.predicted_wrench.wrench.force.z, 0.0)
        self.assertTrue(result.result.predicted_wrench.header.frame_id.endswith(
            'alpha_left/ee_base_link'))
        self.handle = None

    def test_tf_outage_aborts_and_stops_publication(self):
        self.handle = self.goal()
        self.wait(lambda: len(self.feedback) > 1)
        self.publish_enabled = False
        result = self.future(self.handle.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('stale', result.result.message)
        self.handle = None
        self.pump(0.1)
        count = len(self.messages)
        self.pump(0.2)
        self.assertEqual(len(self.messages), count)

    def test_invalid_goals_and_capture_timeout(self):
        for arm, duration in [('both', 0.0), ('left', -1.0), ('right', float('nan'))]:
            self.assertFalse(self.goal(arm, duration).accepted)
        self.publish_enabled = False
        self.pump(0.5)
        self.handle = self.goal()
        result = self.future(self.handle.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.result.grasp_pose.header.frame_id, '')
        self.handle = None
