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
from sura_task_priority_actions.action import NetPullAdmittance

ROOT = '/test_admittance'
TASK = ROOT + '/alpha/controller/task_priority/tasks/base_pose'
ACTION = ROOT + '/manipulation/net_pull_admittance'


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('sura_task_priority_actions')
    return launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'net_pull_admittance.launch.py')),
            launch_arguments={
                'robot_namespace': 'test_admittance',
                'params_file': os.path.join(os.path.dirname(__file__), 'net_pull_admittance_test.yaml'),
            }.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestNetPullAdmittance(unittest.TestCase):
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
                cls.current.parameter_writes.extend((p.name, p.value) for p in values)
                for p in values:
                    if p.name == 'tasks.base_pose.auto_update_target_pose':
                        counter = 'reject_restore_attempts' if p.value else 'reject_disable_attempts'
                        if getattr(cls.current, counter) > 0:
                            setattr(cls.current, counter, getattr(cls.current, counter) - 1)
                            return SetParametersResult(
                                successful=False,
                                reason='Task priority is busy; retry the parameter update')
            return SetParametersResult(successful=True)

        cls.parameter_callback = cls.node.add_on_set_parameters_callback(parameters)
        cls.state_pub = cls.node.create_publisher(TaskState, TASK + '/state', 10)
        cls.wrench_pub = cls.node.create_publisher(WrenchStamped, ROOT + '/wrench', 10)
        cls.target_sub = cls.node.create_subscription(
            PoseStamped, TASK + '/target', lambda msg: cls.current.target(msg) if cls.current else None, 10)
        cls.velocity_sub = cls.node.create_subscription(
            TwistStamped, TASK + '/feedforward',
            lambda msg: cls.current.velocity(msg) if cls.current else None, 10)
        cls.client = ActionClient(cls.node, NetPullAdmittance, ACTION)
        cls.state_client = cls.node.create_client(GetState, '/net_pull_admittance_action_server/get_state')
        cls.change_client = cls.node.create_client(ChangeState, '/net_pull_admittance_action_server/change_state')
        cls.server_parameters = AsyncParameterClient(cls.node, '/net_pull_admittance_action_server')
        cls.tf = StaticTransformBroadcaster(cls.node)
        cls.dynamic_tf = TransformBroadcaster(cls.node)
        tf = TransformStamped()
        tf.header.frame_id = 'test_admittance/base_link'
        tf.child_frame_id = 'test_admittance/wrist'
        tf.transform.translation.x = 0.0
        tf.transform.translation.y = 0.0
        tf.transform.rotation.w = 1.0
        cls.tf.sendTransform(tf)
        if not cls.state_client.wait_for_service(timeout_sec=15.0):
            raise AssertionError('Lifecycle node unavailable')
        if not cls.client.wait_for_server(timeout_sec=15.0):
            raise AssertionError('NetPullAdmittance action unavailable')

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
        self.reject_disable_attempts = self.reject_restore_attempts = 0
        self.follow = True
        self.echo = True
        self.enabled = True
        self.publish_state = True
        self.publish_wrench = True
        self.wrench_frame = 'test_admittance/wrist'
        self.frozen_stamp = None
        self.delayed_tf = False
        self.tf_stamp_lag = 0.0
        self.pending_transforms = []
        self.stiffness = 100.0
        self.anchor = 0.0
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
                for axis in ('x', 'y', 'z'):
                    measured = getattr(self.measured.position, axis)
                    target = getattr(self.reference.position, axis)
                    setattr(self.measured.position, axis, measured + 0.2 * (target - measured))
                self.measured.orientation = deepcopy(self.reference.orientation)
            msg = TaskState()
            msg.id = 'base_pose'
            msg.enabled = msg.active = self.enabled
            msg.has_frame_pose = True
            msg.frame_id = 'test_admittance/base_link'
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
            msg.wrench.force.x -= self.stiffness * (self.measured.position.x - self.anchor)
            msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = self.torque
            if self.delayed_tf:
                tf = TransformStamped()
                tf.header.frame_id = 'test_admittance/base_link'
                tf.child_frame_id = msg.header.frame_id
                tf.header.stamp = (Time.from_msg(msg.header.stamp) -
                                   Duration(seconds=self.tf_stamp_lag)).to_msg()
                tf.transform.translation.x = 0.0
                tf.transform.rotation.w = 1.0
                self.pending_transforms.append((time.monotonic() + 0.01, tf))
            self.wrench_pub.publish(msg)

    def publish_delayed_transforms(self):
        while self.pending_transforms and self.pending_transforms[0][0] <= time.monotonic():
            _, transform = self.pending_transforms.pop(0)
            self.dynamic_tf.sendTransform(transform)

    def goal(self, force=2.0, frame='test_admittance/wrist', distance=0.2,
             timeout=8.0, topic=None):
        g = NetPullAdmittance.Goal()
        g.target_wrench.header.frame_id = frame
        g.target_wrench.wrench.force.x = float(force)
        g.force_topic = topic if topic is not None else ROOT + '/wrench'
        g.max_displacement, g.timeout_sec = float(distance), float(timeout)
        return self.future(self.client.send_goal_async(
            g, feedback_callback=lambda msg: self.feedback.append(msg.feedback)))

    def start(self, **kwargs):
        self.handle = self.goal(**kwargs)
        self.assertTrue(self.handle.accepted)
        return self.handle

    def result(self, expected_auto=True):
        result = self.future(self.handle.get_result_async())
        self.pump(0.05)
        self.assertTrue(self.parameter_writes)
        self.assertTrue(all(name == 'tasks.base_pose.auto_update_target_pose'
                            for name, _ in self.parameter_writes))
        self.assertEqual(self.parameter_writes[-1],
                         ('tasks.base_pose.auto_update_target_pose', True))
        self.assertEqual(self.node.get_parameter('tasks.base_pose.auto_update_target_pose').value,
                         expected_auto)
        last = self.velocities[-1].twist
        self.assertEqual([last.linear.x, last.linear.y, last.linear.z,
                          last.angular.x, last.angular.y, last.angular.z], [0.0] * 6)
        return result

    def cancel(self):
        self.assertTrue(self.future(self.handle.cancel_goal_async()).goals_canceling)
        return self.result()

    def configure_server_gains(self, gains, admittance=None, success=None, settle=None):
        # Only the action server's own parameters are changed, while unconfigured.
        # The action manages only auto_update_target_pose on the fake controller.
        request = ChangeState.Request()
        for transition in (Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_CLEANUP):
            request.transition.id = transition
            self.assertTrue(self.future(self.change_client.call_async(request)).success)
        values = [Parameter('compensation_gains', value=gains)]
        if admittance is not None:
            values.append(Parameter('admittance_gains', value=admittance))
        if success is not None:
            values.append(Parameter('success_on_force_reached', value=success))
        if settle is not None:
            values.append(Parameter('settle_time_sec', value=settle))
        response = self.future(self.server_parameters.set_parameters(values))
        self.assertTrue(all(r.successful for r in response.results))
        for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request.transition.id = transition
            self.assertTrue(self.future(self.change_client.call_async(request)).success)
        self.assertTrue(self.client.wait_for_server(timeout_sec=5.0))
        self.wait(lambda: self.state_pub.get_subscription_count() > 0)
        self.pump(0.15)

    def test_success_after_stable_force_and_confirmed_hold(self):
        try:
            self.configure_server_gains([0.0] * 6, [0.02] * 6, True, 0.3)
            self.stiffness = 0.0
            self.start(force=0.0, timeout=3.0)
            result = self.result()
            self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
            self.assertTrue(result.result.success)
            self.assertTrue(result.result.force_reached)
            self.assertTrue(result.result.hold_confirmed)
            self.assertEqual(result.result.reason, 'FORCE_REACHED')
        finally:
            self.configure_server_gains([0.0] * 6, [0.02] * 6, False, 0.1)

    def test_elastic_net_holding_disturbance_cancel_and_history(self):
        self.start(timeout=16.0)
        self.wait(lambda: any(f.phase == 'HOLDING' for f in self.feedback), 7.0)
        self.assertAlmostEqual(-100 * self.measured.position.x, 2.0, delta=0.12)
        self.feedback.clear()
        self.anchor = 0.01
        self.wait(lambda: any(f.phase == 'REGULATING' for f in self.feedback))
        self.wait(lambda: any(f.phase == 'HOLDING' for f in self.feedback), 7.0)
        self.assertTrue(self.cancel().result.hold_confirmed)
        paths = []
        sub = self.node.create_subscription(
            Path, ACTION + '/path', paths.append,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        try:
            self.wait(lambda: bool(paths))
            self.assertEqual(paths[-1].header.frame_id, 'world_ned')
            self.assertGreater(len(paths[-1].poses), 2)
            self.assertLessEqual(len(paths[-1].poses), 2000)
            self.assertAlmostEqual(paths[-1].poses[0].pose.position.x, 0.0)
            stamps = [p.header.stamp.sec * 1000000000 + p.header.stamp.nanosec
                      for p in paths[-1].poses]
            self.assertEqual(stamps, sorted(stamps))
        finally:
            self.node.destroy_subscription(sub)
        topics = self.node.get_publisher_names_and_types_by_node(
            'net_pull_admittance_action_server', '/')
        self.assertFalse(any('left_pose' in name or 'right_pose' in name or 'gripper' in name
                             or 'joint_target' in name for name, _ in topics))

    def test_timeout_in_holding_and_in_regulation(self):
        for force in (0.0, 2.0):
            self.feedback.clear()
            self.stiffness = 0.0
            self.start(force=force, timeout=0.7)
            result = self.result()
            self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
            self.assertEqual(result.result.reason, 'TIMEOUT')
            self.assertTrue(result.result.hold_confirmed)
            phase = 'HOLDING' if force == 0 else 'REGULATING'
            self.assertTrue(any(f.phase == phase for f in self.feedback))

    def test_displacement_limit(self):
        self.stiffness = 0.0
        self.start(distance=0.005)
        self.assertEqual(self.result().result.reason, 'MOTION_LIMIT')
        self.assertTrue(all(abs(p.pose.position.x) <= 0.005 for p in self.targets))

    def test_overload_missing_frame_and_missing_wrench(self):
        self.force[0] = 21.0
        self.start()
        self.assertEqual(self.result().result.reason, 'OVERLOAD')
        self.force[0] = 0.0
        self.start(frame='no_such_goal_frame')
        self.assertEqual(self.result().result.reason, 'TF_ERROR')
        self.publish_wrench = False
        self.start()
        self.assertEqual(self.result().result.reason, 'PREPARATION_TIMEOUT')

    def test_loss_and_replay(self):
        for replay in (False, True):
            self.publish_wrench = True
            self.frozen_stamp = None
            self.feedback.clear()
            self.start(force=0.0)
            self.wait(lambda: any(f.phase == 'HOLDING' for f in self.feedback))
            if replay:
                self.frozen_stamp = self.node.get_clock().now().to_msg()
            else:
                self.publish_wrench = False
            self.assertEqual(self.result().result.reason, 'DATA_LOSS')

    def test_zero_gains_supervise_without_motion_and_restore_pose_option(self):
        try:
            self.configure_server_gains([0.0] * 6, [0.0] * 6)
            self.node.set_parameters([Parameter(
                'tasks.base_pose.auto_update_target_pose', value=True)])
            self.parameter_writes.clear()
            self.start(timeout=0.7)
            self.assertEqual(self.result(expected_auto=True).result.reason, 'TIMEOUT')
            self.assertTrue(all(abs(p.pose.position.x) < 1e-12 for p in self.targets))
        finally:
            self.node.set_parameters([Parameter(
                'tasks.base_pose.auto_update_target_pose', value=False)])
            self.configure_server_gains([0.0] * 6, [0.02] * 6)

    def test_invalid_and_concurrent_goals(self):
        for kwargs in ({'force': float('nan')}, {'frame': ''}, {'distance': 0.0},
                       {'distance': 2.0}, {'timeout': 0.0}, {'topic': TASK + '/target'}):
            self.assertFalse(self.goal(**kwargs).accepted, kwargs)
        self.start(topic='')
        self.assertFalse(self.goal().accepted)
        self.assertEqual(self.cancel().status, GoalStatus.STATUS_CANCELED)

    def test_deactivation_and_state_loss(self):
        self.start(force=0.0)
        self.wait(lambda: any(f.phase == 'HOLDING' for f in self.feedback))
        self.publish_state = False
        result = self.result()
        self.assertEqual(result.result.reason, 'DATA_LOSS')
        self.assertFalse(result.result.hold_confirmed)
        self.publish_state = True
        self.pump(0.1)
        self.start()
        request = ChangeState.Request()
        request.transition.id = Transition.TRANSITION_DEACTIVATE
        try:
            self.assertTrue(self.future(self.change_client.call_async(request)).success)
            self.assertEqual(self.result().result.reason, 'DEACTIVATED')
        finally:
            request.transition.id = Transition.TRANSITION_ACTIVATE
            self.assertTrue(self.future(self.change_client.call_async(request)).success)

    def test_compensation_limits_and_automatic_pose_option(self):
        try:
            self.configure_server_gains([-0.001, 0.0, 0.0, 0.0, 0.0, 0.0])
            self.force[2] = 2.0
            self.start()
            self.wait(lambda: any(v.twist.linear.x < -1e-5 for v in self.velocities))
            for msg in self.velocities:
                twist = msg.twist
                self.assertEqual(msg.header.frame_id, 'world_ned')
                self.assertEqual(twist.angular.x, 0.0)
                self.assertEqual(twist.angular.y, 0.0)
                self.assertLessEqual(math.sqrt(twist.linear.x**2 + twist.linear.y**2 +
                                              twist.linear.z**2), 0.050001)
                self.assertLessEqual(abs(twist.angular.z), 0.050001)
            self.cancel()
            self.node.set_parameters([Parameter(
                'tasks.base_pose.auto_update_target_pose', value=True)])
            self.parameter_writes.clear()
            self.feedback.clear()
            self.start()
            self.wait(lambda: any(f.phase in ('REGULATING', 'HOLDING') for f in self.feedback))
            self.assertFalse(self.node.get_parameter('tasks.base_pose.auto_update_target_pose').value)
            self.assertTrue(self.cancel().result.hold_confirmed)
        finally:
            if self.handle and self.handle.accepted:
                self.future(self.handle.cancel_goal_async())
                self.future(self.handle.get_result_async())
            self.node.set_parameters([Parameter(
                'tasks.base_pose.auto_update_target_pose', value=False)])
            self.configure_server_gains([0.0] * 6)

    def test_busy_pose_option_updates_retry_and_restore_after_cancel(self):
        self.node.set_parameters([Parameter(
            'tasks.base_pose.auto_update_target_pose', value=True)])
        self.parameter_writes.clear()
        self.reject_disable_attempts = 2
        self.start(timeout=8.0)
        self.wait(lambda: any(f.phase in ('REGULATING', 'HOLDING') for f in self.feedback))
        self.assertFalse(self.node.get_parameter('tasks.base_pose.auto_update_target_pose').value)
        self.reject_restore_attempts = 2
        result = self.cancel()
        self.assertEqual(result.status, GoalStatus.STATUS_CANCELED)
        self.assertIn('auto_update_target_pose restored to true', result.result.message)
        self.assertGreaterEqual(sum(not value for _, value in self.parameter_writes), 3)
        self.assertGreaterEqual(sum(value for _, value in self.parameter_writes), 3)

    def test_restore_timeout_rejects_new_goals_until_background_restore_completes(self):
        self.start(timeout=8.0)
        self.wait(lambda: any(f.phase in ('REGULATING', 'HOLDING') for f in self.feedback))
        self.reject_restore_attempts = 10000
        try:
            self.assertTrue(self.future(self.handle.cancel_goal_async()).goals_canceling)
            result = self.future(self.handle.get_result_async())
            self.assertEqual(result.status, GoalStatus.STATUS_CANCELED)
            self.assertFalse(result.result.success)
            self.assertEqual(result.result.reason, 'PARAMETER_RESTORE_ERROR')
            self.assertFalse(self.node.get_parameter('tasks.base_pose.auto_update_target_pose').value)
            self.assertFalse(self.goal().accepted)
        finally:
            self.reject_restore_attempts = 0
            self.wait(lambda: self.node.get_parameter('tasks.base_pose.auto_update_target_pose').value)
            self.pump(0.1)
        self.feedback.clear()
        self.start(timeout=8.0)
        self.wait(lambda: any(f.phase in ('REGULATING', 'HOLDING') for f in self.feedback))
        self.assertTrue(self.cancel().result.hold_confirmed)
