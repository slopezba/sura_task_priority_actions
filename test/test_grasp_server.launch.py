"""Run after building: fake task controller, real lifecycle/action/TF transport."""
from copy import deepcopy
import math
import os
import time
import unittest

import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from tf2_ros import StaticTransformBroadcaster
from task_priority_kinematic_control.msg import TaskState
from sura_task_priority_actions.action import Grasp

ROOT = '/test_grasp'


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('sura_task_priority_actions')
    return launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'grasp.launch.py')),
            launch_arguments={
                'robot_namespace': 'test_grasp', 'autostart': 'true',
                'params_file': os.path.join(os.path.dirname(__file__), 'grasp_test.yaml'),
            }.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class Harness:
    def __init__(self):
        self.node = rclpy.create_node('grasp_fake_controller')
        self.states = [self.node.create_publisher(
            TaskState, f'{ROOT}/alpha/controller/task_priority/tasks/{side}_pose/state', 10)
            for side in ('left', 'right')]
        self.subs = [self.node.create_subscription(
            PoseStamped, f'{ROOT}/alpha/controller/task_priority/tasks/{side}_pose/target',
            lambda msg, i=i: self.target(i, msg), 10) for i, side in enumerate(('left', 'right'))]
        self.object = self.node.create_publisher(PoseStamped, f'{ROOT}/object_pose', 10)
        self.client = ActionClient(self.node, Grasp, f'{ROOT}/manipulation/grasp')
        self.tf = StaticTransformBroadcaster(self.node)
        self.timer = self.node.create_timer(0.02, self.publish)
        self.reset()

    def reset(self):
        self.enabled = [True, True]
        self.publish_state = [True, True]
        self.follow = [True, True]
        self.echo = [True, True]
        self.measured = [Pose(), Pose()]
        self.command = [Pose(), Pose()]
        self.targets = [[], []]
        self.feedback = []
        for pose in self.measured + self.command:
            pose.orientation.w = 1.0

    def target(self, i, msg):
        self.targets[i].append(deepcopy(msg))
        if self.echo[i]:
            self.command[i] = deepcopy(msg.pose)

    def publish(self):
        for i, side in enumerate(('left', 'right')):
            if not self.publish_state[i]:
                continue
            if self.follow[i]:
                self.measured[i] = deepcopy(self.command[i])
            msg = TaskState()
            msg.id = f'{side}_pose'
            msg.enabled = msg.active = self.enabled[i]
            msg.has_frame_pose = True
            # This is the link name; measured pose itself is in world_ned.
            msg.frame_id = f'cirtesub/alpha_{side}/standard_jaws_tool'
            msg.frame_pose = deepcopy(self.measured[i])
            p, q = self.command[i].position, self.command[i].orientation
            msg.target = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
            self.states[i].publish(msg)

    def wait(self, predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        if not predicate():
            raise AssertionError('Timed out waiting for ROS condition')

    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def future(self, future, timeout=5.0):
        self.wait(future.done, timeout)
        return future.result()

    def goal(self, arm='right', timeout=4.0, position=0.02, orientation=0.1, topic=None):
        msg = Grasp.Goal()
        msg.object_pose_topic = topic or f'{ROOT}/object_pose'
        msg.arm = arm
        msg.position_threshold = position
        msg.orientation_threshold = orientation
        msg.timeout_sec = timeout
        return self.future(self.client.send_goal_async(
            msg, feedback_callback=lambda value: self.feedback.append(value.feedback)))

    def observation(self, x, y=0., z=0., frame='world_ned', age=0., stamp=None, valid=True):
        msg = PoseStamped()
        msg.header.frame_id = frame
        msg.header.stamp = stamp or (self.node.get_clock().now() - Duration(seconds=age)).to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(x), float(y), float(z)
        msg.pose.orientation.w = 1.0 if valid else 0.0
        self.object.publish(msg)
        return msg

    def cancel(self, goal):
        self.future(goal.cancel_goal_async())
        return self.future(goal.get_result_async(), 3.0)


class TestGraspServer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.h = Harness()
        cls.state_client = cls.h.node.create_client(GetState, '/grasp_action_server/get_state')
        cls.change_client = cls.h.node.create_client(ChangeState, '/grasp_action_server/change_state')
        if not cls.state_client.wait_for_service(timeout_sec=15.):
            raise AssertionError('Lifecycle node not available')

        def active():
            future = cls.state_client.call_async(GetState.Request())
            result = cls.h.future(future)
            return result.current_state.id == State.PRIMARY_STATE_ACTIVE

        cls.h.wait(active, 15.)
        if not cls.h.client.wait_for_server(timeout_sec=5.):
            raise AssertionError('Grasp action unavailable')

    @classmethod
    def tearDownClass(cls):
        cls.h.client.destroy()
        cls.h.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        self.goal = None
        self.h.reset()
        self.h.wait(lambda: all(pub.get_subscription_count() for pub in self.h.states))
        self.h.pump(0.15)

    def tearDown(self):
        self.h.publish_state = [True, True]
        self.h.enabled = [True, True]
        self.h.echo = [True, True]
        if self.goal and self.goal.accepted:
            result = self.goal.get_result_async()
            if not result.done():
                self.h.cancel(self.goal)
        self.h.pump(0.1)

    def start(self, **kwargs):
        self.goal = self.h.goal(**kwargs)
        self.assertTrue(self.goal.accepted)
        self.h.wait(lambda: self.h.object.get_subscription_count() > 0)
        self.h.pump(.05)
        return self.goal

    def test_right_success_and_feedback(self):
        goal = self.start()
        self.h.observation(.2, -.1, .3)
        result = self.h.future(goal.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.success)
        self.assertLessEqual(result.result.final_position_error, .02)
        self.assertEqual(self.h.targets[0], [])
        self.assertTrue(self.h.targets[1])
        self.assertTrue(any(f.phase == 'SETTLING' for f in self.h.feedback))

    def test_left_tracks_new_pose(self):
        self.h.follow[0] = False
        goal = self.start(arm='left')
        self.h.observation(.5)
        self.h.wait(lambda: len(self.h.targets[0]) >= 1)
        self.h.observation(.3)
        self.h.wait(lambda: len(self.h.targets[0]) >= 2)
        self.assertAlmostEqual(self.h.targets[0][-1].pose.position.x, .3)
        self.h.follow[0] = True
        self.assertEqual(self.h.future(goal.get_result_async()).status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(self.h.targets[1], [])

    def test_perception_loss_keeps_last_target(self):
        self.h.follow[1] = False
        goal = self.start(timeout=4.)
        self.h.observation(.4)
        self.h.wait(lambda: bool(self.h.targets[1]))
        result = goal.get_result_async()
        self.h.pump(1.2)
        self.assertFalse(result.done())
        self.assertAlmostEqual(self.h.targets[1][-1].pose.position.x, .4)
        self.h.follow[1] = True
        self.assertEqual(self.h.future(result).status, GoalStatus.STATUS_SUCCEEDED)

    def test_cancel_holds_current_pose(self):
        self.h.follow[1] = False
        self.h.measured[1].position.x = .05
        goal = self.start()
        self.h.observation(.5)
        self.h.wait(lambda: bool(self.h.targets[1]))
        result = self.h.cancel(goal)
        self.assertEqual(result.status, GoalStatus.STATUS_CANCELED)
        self.assertAlmostEqual(self.h.targets[1][-1].pose.position.x, .05)
        self.assertIn('hold target confirmed', result.result.message)

    def test_timeout_includes_initial_wait_and_confirms_hold(self):
        goal = self.start(timeout=.4)
        result = self.h.future(goal.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('timeout', result.result.message)
        self.assertIn('hold target confirmed', result.result.message)

    def test_stale_controller_state_aborts(self):
        self.h.follow[1] = False
        goal = self.start()
        self.h.observation(.5)
        self.h.wait(lambda: bool(self.h.targets[1]))
        self.h.publish_state[1] = False
        result = self.h.future(goal.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('stale/invalid', result.result.message)
        self.assertIn('could NOT be sent', result.result.message)

    def test_reject_invalid_inactive_and_concurrent_goals(self):
        for kwargs in ({'arm': 'other'}, {'position': 0.}, {'orientation': -1.}, {'timeout': float('nan')}):
            self.assertFalse(self.h.goal(**kwargs).accepted)
        self.h.enabled[1] = False
        self.h.pump(.1)
        self.assertFalse(self.h.goal().accepted)
        self.h.enabled[1] = True
        self.h.pump(.1)
        goal = self.start()
        self.assertFalse(self.h.goal(arm='left').accepted)
        self.h.cancel(goal)

    def test_rejected_target_cannot_succeed_even_if_measured_pose_is_close(self):
        self.h.echo[1] = self.h.follow[1] = False
        self.h.measured[1].position.x = .2
        goal = self.start(timeout=.9)
        self.h.observation(.2)
        result = self.h.future(goal.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(result.result.success)
        self.assertIn('NOT confirmed', result.result.message)

    def test_tf_transforms_position_and_preserves_world_orientation(self):
        transform = TransformStamped()
        transform.header.frame_id = 'world_ned'
        transform.child_frame_id = 'grasp_test_camera'
        transform.header.stamp = self.h.node.get_clock().now().to_msg()
        transform.transform.translation.x = 1.
        transform.transform.translation.y = -.5
        transform.transform.translation.z = .2
        transform.transform.rotation.z = math.sqrt(.5)
        transform.transform.rotation.w = math.sqrt(.5)
        self.h.tf.sendTransform(transform)
        self.h.pump(.2)
        goal = self.start()
        self.h.observation(.1, z=.3, frame='grasp_test_camera')
        self.h.wait(lambda: bool(self.h.targets[1]))
        target = self.h.targets[1][0]
        self.assertEqual(target.header.frame_id, 'world_ned')
        self.assertAlmostEqual(target.pose.position.x, 1., places=5)
        self.assertAlmostEqual(target.pose.position.y, -.4, places=5)
        self.assertAlmostEqual(target.pose.position.z, .5, places=5)
        self.assertAlmostEqual(abs(target.pose.orientation.z), math.sqrt(.5), places=5)
        self.assertEqual(self.h.future(goal.get_result_async()).status, GoalStatus.STATUS_SUCCEEDED)

    def test_ignores_stale_invalid_missing_tf_and_out_of_order_poses(self):
        self.h.follow[1] = False
        goal = self.start()
        self.h.observation(.7, age=2.)
        self.h.pump(.08)
        self.h.observation(.7, valid=False)
        self.h.pump(.08)
        self.h.observation(.7, frame='grasp_missing_frame')
        self.h.pump(.1)
        self.assertEqual(self.h.targets[1], [])
        valid = self.h.observation(.6)
        self.h.wait(lambda: bool(self.h.targets[1]))
        self.h.observation(.8, stamp=valid.header.stamp)
        self.h.pump(.1)
        self.assertAlmostEqual(self.h.targets[1][-1].pose.position.x, .6)
        self.h.cancel(goal)

    def test_dwell_resets_after_leaving_tolerance(self):
        self.h.follow[1] = False
        goal = self.start()
        self.h.observation(.4)
        self.h.wait(lambda: bool(self.h.targets[1]))
        result = goal.get_result_async()
        self.h.measured[1].position.x = .4
        self.h.pump(.25)
        self.h.measured[1].position.x = .1
        self.h.pump(.1)
        self.h.measured[1].position.x = .4
        self.h.pump(.3)
        self.assertFalse(result.done())
        self.assertEqual(self.h.future(result).status, GoalStatus.STATUS_SUCCEEDED)


    def test_task_deactivation_aborts_without_activating_it(self):
        self.h.follow[1] = False
        goal = self.start()
        self.h.observation(.5)
        self.h.wait(lambda: bool(self.h.targets[1]))
        self.h.enabled[1] = False
        result = self.h.future(goal.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertFalse(self.h.enabled[1])

    def test_lifecycle_deactivation_stops_and_rejects_until_reactivated(self):
        self.h.follow[1] = False
        goal = self.start()
        self.h.observation(.5)
        self.h.wait(lambda: bool(self.h.targets[1]))
        request = ChangeState.Request()
        request.transition.id = Transition.TRANSITION_DEACTIVATE
        try:
            self.assertTrue(self.h.future(self.change_client.call_async(request)).success)
            result = self.h.future(goal.get_result_async())
            self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
            self.assertIn('Server deactivated', result.result.message)
            self.assertFalse(self.h.goal().accepted)
        finally:
            request.transition.id = Transition.TRANSITION_ACTIVATE
            self.assertTrue(self.h.future(self.change_client.call_async(request)).success)
            self.h.pump(.1)
