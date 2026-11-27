"""Real action/TF/parameter transport with a fake base controller; no robot motion."""
from copy import deepcopy
import math
import os
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped, TwistStamped, WrenchStamped
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import Path
import pytest
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from task_priority_kinematic_control.msg import TaskState
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from sura_task_priority_actions.action import PullNet

ROOT = '/test_pull'
TASK = ROOT + '/alpha/controller/task_priority/tasks/base_pose'
ACTION = ROOT + '/manipulation/pull_net'


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('sura_task_priority_actions')
    return launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'pull_net.launch.py')),
            launch_arguments={
                'robot_namespace': 'test_pull',
                'params_file': os.path.join(os.path.dirname(__file__), 'pull_net_test.yaml'),
            }.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestPullNet(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('fake_controller', namespace=ROOT)
        cls.node.declare_parameter('tasks.base_pose.auto_update_target_pose', False)
        cls.node.declare_parameter('active_base_dofs', [0, 1, 2, 3, 4, 5])
        cls.node.declare_parameter('tasks.base_pose.activation', [1, 1, 1, 0, 0, 1])
        cls.current = None

        def parameters(values):
            if cls.current:
                cls.current.parameter_writes.extend(p.name for p in values)
            return SetParametersResult(successful=True)

        cls.parameter_callback = cls.node.add_on_set_parameters_callback(parameters)
        cls.state_pub = cls.node.create_publisher(TaskState, TASK + '/state', 10)
        cls.wrench_pub = cls.node.create_publisher(WrenchStamped, ROOT + '/wrench', 10)
        cls.target_sub = cls.node.create_subscription(
            PoseStamped, TASK + '/target', lambda msg: cls.current.target(msg) if cls.current else None, 10)
        cls.velocity_sub = cls.node.create_subscription(
            TwistStamped, TASK + '/feedforward',
            lambda msg: cls.current.velocity(msg) if cls.current else None, 10)
        cls.client = ActionClient(cls.node, PullNet, ACTION)
        cls.state_client = cls.node.create_client(GetState, '/pull_net_action_server/get_state')
        cls.change_client = cls.node.create_client(ChangeState, '/pull_net_action_server/change_state')
        cls.server_parameters = AsyncParameterClient(cls.node, '/pull_net_action_server')
        cls.tf = StaticTransformBroadcaster(cls.node)
        cls.dynamic_tf = TransformBroadcaster(cls.node)
        tf = TransformStamped()
        tf.header.frame_id = 'test_pull/base_link'
        tf.child_frame_id = 'test_pull/wrist'
        tf.transform.translation.x = 0.4
        tf.transform.translation.y = 0.1
        tf.transform.rotation.w = 1.0
        cls.tf.sendTransform(tf)
        if not cls.state_client.wait_for_service(timeout_sec=15.0):
            raise AssertionError('Lifecycle node unavailable')
        if not cls.client.wait_for_server(timeout_sec=15.0):
            raise AssertionError('PullNet action unavailable')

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
        self.parameter_writes = []
        self.follow = True
        self.echo = True
        self.enabled = True
        self.publish_state = True
        self.publish_wrench = True
        self.wrench_frame = 'test_pull/wrist'
        self.frozen_stamp = None
        self.delayed_tf = False
        self.tf_stamp_lag = 0.0
        self.pending_transforms = []
        self.force = [0.0, 0.0, 0.0]
        self.torque = [0.0, 0.0, 0.0]
        self.measured = Pose()
        self.measured.orientation.w = 1.0
        self.reference = deepcopy(self.measured)
        self.targets = []
        self.velocities = []
        self.feedback = []
        type(self).current = self
        self.timer = self.node.create_timer(0.02, self.publish)
        self.tf_timer = self.node.create_timer(0.005, self.publish_delayed_transforms)
        self.wait(lambda: self.state_pub.get_subscription_count() > 0)

        def active():
            response = self.future(self.state_client.call_async(GetState.Request()))
            return response.current_state.id == State.PRIMARY_STATE_ACTIVE

        self.wait(active, 15.0)
        self.pump(0.1)
        self.assertFalse(self.node.get_parameter('tasks.base_pose.auto_update_target_pose').value)

    def tearDown(self):
        self.publish_state = self.publish_wrench = self.echo = self.enabled = True
        if self.handle and self.handle.accepted:
            self.future(self.handle.cancel_goal_async())
            self.future(self.handle.get_result_async())
        self.pump(0.15)
        self.node.set_parameters([Parameter(
            'tasks.base_pose.auto_update_target_pose', value=False)])
        self.node.destroy_timer(self.timer)
        self.node.destroy_timer(self.tf_timer)
        type(self).current = None

    def target(self, msg):
        self.targets.append(deepcopy(msg))
        if self.echo:
            self.reference = deepcopy(msg.pose)

    def velocity(self, msg):
        self.velocities.append(deepcopy(msg))

    def publish(self):
        if self.publish_state:
            if self.follow:
                self.measured = deepcopy(self.reference)
            msg = TaskState()
            msg.id = 'base_pose'
            msg.enabled = msg.active = self.enabled
            msg.has_frame_pose = True
            msg.frame_id = 'test_pull/base_link'
            msg.frame_pose = deepcopy(self.measured)
            p, q = self.reference.position, self.reference.orientation
            msg.target = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
            if self.velocities:
                t = self.velocities[-1].twist
                msg.feedforward = [t.linear.x, t.linear.y, t.linear.z,
                                   t.angular.x, t.angular.y, t.angular.z]
            else:
                msg.feedforward = [0.0] * 6
            self.state_pub.publish(msg)
        if self.publish_wrench:
            msg = WrenchStamped()
            msg.header.frame_id = self.wrench_frame
            msg.header.stamp = self.frozen_stamp or self.node.get_clock().now().to_msg()
            msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = self.force
            msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = self.torque
            if self.delayed_tf:
                tf = TransformStamped()
                tf.header.frame_id = 'test_pull/base_link'
                tf.child_frame_id = msg.header.frame_id
                tf.header.stamp = (Time.from_msg(msg.header.stamp) -
                                   Duration(seconds=self.tf_stamp_lag)).to_msg()
                tf.transform.translation.x = 0.4
                tf.transform.rotation.w = 1.0
                self.pending_transforms.append((time.monotonic() + 0.01, tf))
            self.wrench_pub.publish(msg)

    def publish_delayed_transforms(self):
        while self.pending_transforms and self.pending_transforms[0][0] <= time.monotonic():
            _, transform = self.pending_transforms.pop(0)
            self.dynamic_tf.sendTransform(transform)

    def goal(self, x=-0.02, y=0.0, z=0.0, duration=0.3, timeout=2.0, topic=None):
        g = PullNet.Goal()
        g.displacement.x, g.displacement.y, g.displacement.z = float(x), float(y), float(z)
        g.force_topic = topic if topic is not None else ROOT + '/wrench'
        g.duration_sec, g.timeout_sec = duration, timeout
        return self.future(self.client.send_goal_async(
            g, feedback_callback=lambda msg: self.feedback.append(msg.feedback)))

    def start(self, **kwargs):
        self.handle = self.goal(**kwargs)
        self.assertTrue(self.handle.accepted)
        return self.handle

    def result(self, expected_auto=False):
        result = self.future(self.handle.get_result_async())
        self.pump(0.05)
        self.assertTrue(result.result.parameters_restored)
        self.assertEqual(self.parameter_writes, [], "PullNet must never write controller parameters")
        self.assertEqual(self.node.get_parameter('tasks.base_pose.auto_update_target_pose').value,
                         expected_auto)
        last = self.velocities[-1].twist
        self.assertEqual([last.linear.x, last.linear.y, last.linear.z,
                          last.angular.x, last.angular.y, last.angular.z], [0.0] * 6)
        return result

    def cancel(self):
        self.assertTrue(self.future(self.handle.cancel_goal_async()).goals_canceling)
        return self.result()

    def configure_server_gains(self, gains):
        # Only the action server's own parameters are changed, while unconfigured.
        # The fake controller's parameters must never be written by PullNet.
        request = ChangeState.Request()
        for transition in (Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_CLEANUP):
            request.transition.id = transition
            self.assertTrue(self.future(self.change_client.call_async(request)).success)
        response = self.future(self.server_parameters.set_parameters([
            Parameter('compensation_gains', value=gains)]))
        self.assertTrue(all(r.successful for r in response.results))
        for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request.transition.id = transition
            self.assertTrue(self.future(self.change_client.call_async(request)).success)
        self.assertTrue(self.client.wait_for_server(timeout_sec=5.0))
        self.wait(lambda: self.state_pub.get_subscription_count() > 0)
        self.pump(0.15)

    def test_zero_gains_allow_automatic_target_without_parameter_writes(self):
        previous = self.future(self.server_parameters.get_parameters([
            'compensation_gains'])).values[0].double_array_value
        try:
            self.configure_server_gains([0.0] * 6)
            self.wrench_frame = 'test_pull/no_tf_needed_with_zero_gains'
            self.force = [2.0, 0.0, 0.0]
            self.node.set_parameters([Parameter(
                'tasks.base_pose.auto_update_target_pose', value=True)])
            self.parameter_writes.clear()
            self.start(timeout=3.0)
            self.wait(lambda: any(f.phase == 'HOLDING' for f in self.feedback))
            self.assertTrue(all(v.twist.linear.x == 0.0 and v.twist.angular.z == 0.0
                                for v in self.velocities))
            self.assertTrue(self.future(self.handle.cancel_goal_async()).goals_canceling)
            self.assertEqual(self.result(expected_auto=True).status, GoalStatus.STATUS_CANCELED)
        finally:
            if self.handle and self.handle.accepted:
                self.future(self.handle.cancel_goal_async())
                self.future(self.handle.get_result_async())
            self.node.set_parameters([Parameter(
                'tasks.base_pose.auto_update_target_pose', value=False)])
            self.configure_server_gains(list(previous))

    def test_rotated_body_path_latched_and_no_arm_publishers(self):
        self.measured.orientation.z = math.sqrt(0.5)
        self.measured.orientation.w = math.sqrt(0.5)
        self.reference = deepcopy(self.measured)
        self.pump(0.1)
        self.start(x=-0.1, z=0.02, duration=0.8, timeout=4.0)
        self.wait(lambda: any(f.phase == 'HOLDING' for f in self.feedback))
        self.assertFalse(self.node.get_parameter('tasks.base_pose.auto_update_target_pose').value)
        self.assertAlmostEqual(self.measured.position.y, -0.1, places=4)
        self.assertAlmostEqual(self.measured.position.z, 0.02, places=4)
        self.assertTrue(self.cancel().result.hold_confirmed)
        paths = []
        sub = self.node.create_subscription(
            Path, ACTION + '/path', paths.append,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        try:
            self.wait(lambda: bool(paths))
            self.assertEqual(paths[-1].header.frame_id, 'world_ned')
            self.assertEqual(len(paths[-1].poses), 31)
            self.assertAlmostEqual(paths[-1].poses[-1].pose.position.y, -0.1, places=6)
            self.assertAlmostEqual(paths[-1].poses[-1].pose.position.z, 0.02, places=6)
            for p in paths[-1].poses:
                self.assertAlmostEqual(p.pose.orientation.z, math.sqrt(0.5))
        finally:
            self.node.destroy_subscription(sub)
        topics = self.node.get_publisher_names_and_types_by_node('pull_net_action_server', '/')
        self.assertFalse(any('left_pose' in name or 'right_pose' in name or 'gripper' in name
                             or 'joint_target' in name for name, _ in topics))

    def test_timeout_during_holding(self):
        self.start(timeout=1.4)
        result = self.result()
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.result.reason, 'TIMEOUT')
        self.assertTrue(result.result.movement_completed)
        self.assertTrue(any(f.phase == 'HOLDING' for f in self.feedback))

    def test_timeout_during_retreat_and_reference_lead(self):
        self.follow = False
        self.start(x=-0.2, duration=0.4, timeout=0.9)
        result = self.result()
        self.assertEqual(result.result.reason, 'TIMEOUT')
        self.assertFalse(result.result.movement_completed)
        self.assertTrue(all(abs(p.pose.position.x) <= 0.04 + 1e-9 for p in self.targets))

    def test_force_compensation_is_base_only_and_bounded(self):
        self.force = [2.0, 0.0, 0.0]
        self.start(timeout=3.0)
        self.wait(lambda: any(v.twist.linear.x < -1e-5 for v in self.velocities))
        for msg in self.velocities:
            t = msg.twist
            self.assertEqual(msg.header.frame_id, 'world_ned')
            self.assertEqual(t.angular.x, 0.0)
            self.assertEqual(t.angular.y, 0.0)
            self.assertLessEqual(math.sqrt(t.linear.x**2 + t.linear.y**2 + t.linear.z**2), 0.020001)
            self.assertLessEqual(abs(t.angular.z), 0.050001)
        self.assertEqual(self.cancel().status, GoalStatus.STATUS_CANCELED)

    def test_wrench_loss_and_replay_abort(self):
        for replay in (False, True):
            self.publish_wrench = True
            self.frozen_stamp = None
            self.feedback.clear()
            self.start(timeout=3.0)
            self.wait(lambda: any(f.phase == 'PULLING' for f in self.feedback))
            if replay:
                self.frozen_stamp = self.node.get_clock().now().to_msg()
            else:
                self.publish_wrench = False
            self.assertEqual(self.result().result.reason, 'DATA_LOSS')

    def test_missing_transform_and_overload(self):
        self.wrench_frame = 'no_such_wrist'
        self.start()
        self.assertEqual(self.result().result.reason, 'TF_ERROR')
        self.wrench_frame = 'test_pull/wrist'
        self.force = [21.0, 0.0, 0.0]
        self.start()
        self.assertEqual(self.result().result.reason, 'OVERLOAD')

    def test_missing_initial_wrench_does_not_move_base(self):
        self.publish_wrench = False
        self.start(timeout=2.0)
        self.assertEqual(self.result().result.reason, 'PREPARATION_TIMEOUT')
        self.assertTrue(all(abs(p.pose.position.x) < 1e-12 for p in self.targets))

    def test_automatic_target_with_compensation_is_rejected_without_writes(self):
        self.node.set_parameters([Parameter(
            'tasks.base_pose.auto_update_target_pose', value=True)])
        self.parameter_writes.clear()  # Exclude the fixture's own change.
        self.start()
        result = self.result(expected_auto=True)
        self.assertEqual(result.result.reason, 'PARAMETER_ERROR')
        self.assertIn('startup configuration', result.result.message)
        self.assertTrue(all(v.twist.linear.x == 0.0 for v in self.velocities))

    def test_preserves_original_false_parameter(self):
        self.start(timeout=3.0)
        self.wait(lambda: any(f.phase == 'PULLING' for f in self.feedback))
        self.assertEqual(self.cancel().status, GoalStatus.STATUS_CANCELED)

    def test_base_state_loss_and_wrench_frame_change(self):
        self.start(timeout=3.0)
        self.wait(lambda: any(f.phase == 'PULLING' for f in self.feedback))
        self.publish_state = False
        result = self.result()
        self.assertEqual(result.result.reason, 'DATA_LOSS')
        self.assertFalse(result.result.hold_confirmed)
        self.publish_state = True
        self.pump(0.1)
        self.feedback.clear()
        self.start(timeout=3.0)
        self.wait(lambda: any(f.phase == 'PULLING' for f in self.feedback))
        self.wrench_frame = 'different_wrist'
        self.assertEqual(self.result().result.reason, 'FRAME_CHANGED')

    def test_invalid_and_concurrent_goals(self):
        for kwargs in ({'x': float('nan')}, {'x': 2.0}, {'duration': 0.0},
                       {'timeout': 0.3}, {'timeout': float('inf')}, {'topic': TASK + '/target'}):
            self.assertFalse(self.goal(**kwargs).accepted, kwargs)
        self.start()
        self.assertFalse(self.goal().accepted)
        self.cancel()

    def test_empty_force_topic_uses_configured_sensor(self):
        self.start(topic='', timeout=3.0)
        self.wait(lambda: any(f.phase == 'HOLDING' for f in self.feedback))
        self.assertEqual(self.cancel().status, GoalStatus.STATUS_CANCELED)

    def test_wrench_can_arrive_before_corresponding_dynamic_tf(self):
        self.wrench_frame = 'test_pull/dynamic_wrist'
        self.delayed_tf = True
        self.start(timeout=3.0)
        self.wait(lambda: any(f.phase == 'HOLDING' for f in self.feedback))
        self.assertEqual(self.cancel().status, GoalStatus.STATUS_CANCELED)

    def test_small_dynamic_tf_lag_is_accepted(self):
        self.wrench_frame = 'test_pull/lagging_wrist'
        self.delayed_tf = True
        self.tf_stamp_lag = 0.006
        self.start(timeout=3.0)
        self.wait(lambda: any(f.phase == 'HOLDING' for f in self.feedback))
        self.assertEqual(self.cancel().status, GoalStatus.STATUS_CANCELED)

    def test_initial_tf_lag_recovers_and_fixed_wrist_transform_is_cached(self):
        self.wrench_frame = 'test_pull/recovering_wrist'
        self.delayed_tf = True
        self.tf_stamp_lag = 0.112
        self.start(timeout=4.0)
        self.pump(0.2)
        self.assertFalse(any(f.phase == 'PULLING' for f in self.feedback))
        self.tf_stamp_lag = 0.006
        self.wait(lambda: any(f.phase == 'HOLDING' for f in self.feedback))
        self.delayed_tf = False  # Arm is fixed; force/base updates continue.
        self.pending_transforms.clear()
        result = self.handle.get_result_async()
        self.pump(0.4)  # Longer than the configured TF and wrench age limits.
        self.assertFalse(result.done())
        self.assertEqual(self.cancel().status, GoalStatus.STATUS_CANCELED)

    def test_stale_dynamic_tf_is_rejected(self):
        self.wrench_frame = 'test_pull/stale_wrist'
        self.delayed_tf = True
        self.tf_stamp_lag = 0.2
        self.start(timeout=3.0)
        result = self.result()
        self.assertEqual(result.result.reason, 'TF_ERROR')
        self.assertIn('tf_max_age_sec', result.result.message)

    def test_deactivation_stops_without_parameter_writes(self):
        self.start(timeout=4.0)
        self.wait(lambda: any(f.phase == 'PULLING' for f in self.feedback))
        request = ChangeState.Request()
        request.transition.id = Transition.TRANSITION_DEACTIVATE
        try:
            self.assertTrue(self.future(self.change_client.call_async(request)).success)
            self.assertEqual(self.result().result.reason, 'DEACTIVATED')
            self.assertFalse(self.goal().accepted)
        finally:
            request.transition.id = Transition.TRANSITION_ACTIVATE
            self.assertTrue(self.future(self.change_client.call_async(request)).success)
