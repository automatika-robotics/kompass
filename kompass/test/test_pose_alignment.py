"""Correctness unit tests for the pose alignment mode.

These tests exercise ``kompass.components._pose_aligner.PoseAligner`` on a
bare ``Controller`` built via ``object.__new__`` with only the attributes the
helper reads attached — no rclpy runtime, no TF, no publishers, no simulation
required. The core DWA follower is a mock: what is under test is the standoff
geometry, the path handed to the core, when it is rebuilt, the final heading
turn and the action's outcomes.
"""

from __future__ import annotations

import math
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from geometry_msgs.msg import TransformStamped
from kompass_core.models import Robot, RobotGeometry, RobotState, RobotType
from kompass_interfaces.action import AlignToPose, ControlPath

from kompass.components.controller import Controller, ControllerMode
from ros_sugar.config import ComponentRunType
from kompass.components._pose_aligner import PoseAligner, standoff_pose
from kompass.components.defaults import TopicsKeys


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

# A station 2 m ahead of the origin whose x axis points back toward the origin
TARGET = RobotState(x=2.0, y=0.0, yaw=math.pi)


def make_core(distance_tolerance=0.1, orientation_tolerance=0.1) -> MagicMock:
    """Fake core DWA follower: always finds a command, never reaches the end on its own."""
    core = MagicMock()
    core._config.goal_dist_tolerance = distance_tolerance
    core._config.goal_orientation_tolerance = orientation_tolerance
    core.reached_end.return_value = False
    core.loop_step.return_value = True
    core.linear_x_control = [0.2]
    core.linear_y_control = [0.0]
    core.angular_control = [0.0]
    return core


def make_robot(model_type: str) -> Robot:
    """The robot primitive the Controller builds at init: a 0.2 m x 0.4 m cylinder."""
    return Robot(
        robot_type=model_type,
        geometry_type=RobotGeometry.Type.CYLINDER,
        geometry_params=np.array([0.2, 0.4]),
    )


class _StubController(Controller):
    """Controller whose robot description accessors are plain writable attributes.

    They are properties on the real component, derived from the robot config.
    These tests exercise the alignment logic, not that derivation, so the class
    attributes below shadow the properties and let each test inject values.
    """

    robot_ctrl_limits = None
    direct_sensor = True


def make_controller_stub(**overrides) -> Controller:
    """Bare Controller in pose alignment mode with a mocked core and IO."""
    c = object.__new__(_StubController)

    c._main_goal_lock = threading.Lock()
    c._core_lock = threading.RLock()
    c._reached_end = False
    c.robot_state = RobotState(x=0.0, y=0.0, yaw=0.0)

    c.config = MagicMock()
    c.config._mode = ControllerMode.POSE_ALIGNMENT
    c.config.debug = False
    c.config.loop_rate = 1000.0
    c.config.frames.world = "map"
    c.config.alignment_approach_distance = 0.5
    c.config.alignment_target_timeout = 2.0
    c.config.alignment_turn_timeout = 10.0
    c.config.failure_budget = 5

    # Robot description, as the component exposes it
    c._robot = make_robot("DIFFERENTIAL_DRIVE")
    c.robot_ctrl_limits = MagicMock()
    c.robot_ctrl_limits.vy_limits.max_vel = 0.0
    c.robot_ctrl_limits.omega_limits.min_omega = 0.25
    c.robot_ctrl_limits.omega_limits.max_omega = 1.0
    c.robot_ctrl_limits.omega_limits.max_ang = 0.5

    # Core building and the per-step plumbing the helper borrows
    c._core = make_core()
    c._make_core_controller = MagicMock(return_value=c._core)
    c._scan_mount_pose_kwargs = MagicMock(return_value={})
    c._update_state = MagicMock()
    c._update_sensor_data = MagicMock(return_value=True)
    c._core_obstacle_kwargs = MagicMock(return_value={})
    c._publish = MagicMock()
    c._stop_robot = MagicMock()
    c.get_publisher = MagicMock()
    c.callbacks_inputs_check = MagicMock(return_value=True)
    c.direct_sensor = True
    c.in_topic_name = MagicMock(side_effect=lambda key: f"/{key}")
    c.get_callback = MagicMock(return_value=None)
    c.resolve_input_tf = MagicMock(return_value=(True, None))
    c.get_logger = MagicMock()

    c._pose_aligner = PoseAligner(c)

    for k, v in overrides.items():
        setattr(c, k, v)
    return c


def make_goal_handle(
    target: RobotState | None = TARGET,
    standoff: float = 1.0,
    lateral: float = 0.0,
    cancel_after: int | None = None,
):
    """Fake rclpy goal handle. ``cancel_after`` requests a cancel once that many
    feedbacks were published, which ends an otherwise endless loop."""
    gh = SimpleNamespace()
    gh.is_cancel_requested = False
    gh.is_active = True
    gh.canceled = MagicMock()
    gh.abort = MagicMock()
    gh.succeed = MagicMock()
    gh.feedbacks = []

    def _feedback(msg):
        gh.feedbacks.append((msg.distance_error, msg.orientation_error))
        if cancel_after is not None and len(gh.feedbacks) >= cancel_after:
            gh.is_cancel_requested = True

    gh.publish_feedback = _feedback
    gh.request = AlignToPose.Goal()
    gh.request.standoff_distance = standoff
    gh.request.lateral_offset = lateral
    if target is not None:
        gh.request.target.header.frame_id = "map"
        gh.request.target.pose.position.x = target.x
        gh.request.target.pose.position.y = target.y
        gh.request.target.pose.orientation.z = math.sin(target.yaw / 2)
        gh.request.target.pose.orientation.w = math.cos(target.yaw / 2)
    return gh


def installed_paths(core: MagicMock):
    """The (x, y) waypoints of every path handed to the core."""
    return [
        [(p.pose.position.x, p.pose.position.y) for p in call.kwargs["global_path"].poses]
        for call in core.set_path.call_args_list
    ]


# ---------------------------------------------------------------------------
# Standoff geometry
# ---------------------------------------------------------------------------


class TestStandoffPose:
    def test_lies_on_the_target_axis_facing_the_target(self):
        goal = standoff_pose(TARGET, 1.0, 0.0)
        np.testing.assert_allclose((goal.x, goal.y), (1.0, 0.0), atol=1e-9)
        assert abs(goal.yaw) < 1e-9  # facing +x, toward the target

    def test_lateral_offset_runs_along_the_target_y_axis(self):
        goal = standoff_pose(TARGET, 1.0, 0.3)
        # The target's y axis (yaw pi) points along -y of the world
        np.testing.assert_allclose((goal.x, goal.y), (1.0, -0.3), atol=1e-9)

    def test_rotated_target(self):
        target = RobotState(x=0.0, y=0.0, yaw=math.pi / 2)
        goal = standoff_pose(target, 2.0, 0.0)
        np.testing.assert_allclose((goal.x, goal.y), (0.0, 2.0), atol=1e-9)
        np.testing.assert_allclose(goal.yaw, -math.pi / 2)


# ---------------------------------------------------------------------------
# Setup: the mode-owned follower and its motion model
# ---------------------------------------------------------------------------


class TestModeSwitch:
    def test_leaving_alignment_restores_the_path_action(self):
        c = make_controller_stub()
        c.is_node_initialized = MagicMock(return_value=False)
        # The run type setter checks the allowed list the real init builds
        c._Component__allowed_run_types = [ComponentRunType.TIMED, ComponentRunType.ACTION_SERVER]
        c.config._run_type = ComponentRunType.TIMED
        c._activate_alignment_mode()
        assert c.main_action_name == "align_to_pose"
        assert c.run_type == ComponentRunType.ACTION_SERVER
        c._activate_follower_mode()
        assert c.main_action_name == "control_static_path"
        assert c.action_type is ControlPath
        assert c.config._mode == ControllerMode.PATH_FOLLOWER
        assert c.run_type == ComponentRunType.TIMED


class TestSetup:
    def test_uses_the_robots_declared_model(self):
        c = make_controller_stub()
        assert c._pose_aligner.setup(0.0, 0.0)
        robot = c._make_core_controller.call_args.args[1]
        assert robot.robot_type == RobotType.DIFFERENTIAL_DRIVE

        c = make_controller_stub()
        c._robot = make_robot("OMNI")
        assert c._pose_aligner.setup(0.0, 0.0)
        robot = c._make_core_controller.call_args.args[1]
        assert robot.robot_type == RobotType.OMNI

    def test_warns_when_the_smallest_turn_rate_cannot_settle(self):
        # min_omega 0.25 rad/s at 1 Hz is 0.25 rad per step, tolerance 0.1 rad
        c = make_controller_stub()
        c.config.loop_rate = 1.0
        assert c._pose_aligner.setup(0.0, 0.0)
        c.get_logger().warning.assert_called_once()

        c = make_controller_stub()
        assert c._pose_aligner.setup(0.0, 0.0)
        c.get_logger().warning.assert_not_called()

    def test_ackermann_warns_when_the_approach_leg_is_too_short(self):
        # Wheel base 0.2 m, max steering 0.5 rad -> turning radius 0.37 m
        c = make_controller_stub()
        c._robot = make_robot("ACKERMANN")
        assert c._pose_aligner.setup(0.0, 0.0)
        c.get_logger().warning.assert_called_once()

        c = make_controller_stub()
        c._robot = make_robot("ACKERMANN")
        c.config.alignment_approach_distance = 1.0
        assert c._pose_aligner.setup(0.0, 0.0)
        c.get_logger().warning.assert_not_called()

    def test_goal_tolerances_override_the_follower_config(self):
        c = make_controller_stub()
        c._pose_aligner.setup(0.05, 0.02)
        kwargs = c._make_core_controller.call_args.kwargs
        assert kwargs == {"goal_dist_tolerance": 0.05, "goal_orientation_tolerance": 0.02}

    def test_zero_tolerances_keep_the_follower_config(self):
        c = make_controller_stub()
        c._pose_aligner.setup(0.0, 0.0)
        assert c._make_core_controller.call_args.kwargs == {}

    def test_follower_is_rebuilt_only_when_tolerances_change(self):
        c = make_controller_stub()
        c._pose_aligner.setup(0.1, 0.1)
        c._pose_aligner.setup(0.1, 0.1)
        assert c._make_core_controller.call_count == 1
        c._pose_aligner.setup(0.2, 0.1)
        assert c._make_core_controller.call_count == 2

    def test_fails_while_the_scan_mount_pose_is_unknown(self):
        c = make_controller_stub()
        c._scan_mount_pose_kwargs.return_value = None
        assert not c._pose_aligner.setup(0.0, 0.0)
        c._make_core_controller.assert_not_called()


# ---------------------------------------------------------------------------
# The action
# ---------------------------------------------------------------------------


class TestExecuteAction:
    def test_aborts_without_any_target(self):
        c = make_controller_stub()
        c.in_topic_name = MagicMock(return_value=None)  # no alignment_target input bound
        gh = make_goal_handle(target=None)
        result = c._pose_aligner.execute_action(gh)
        gh.abort.assert_called_once()
        assert result.success is False
        c._stop_robot.assert_called()

    def test_path_runs_from_the_robot_along_the_axis_to_the_standoff(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=-2.0, y=1.0, yaw=0.0)
        gh = make_goal_handle(cancel_after=1)
        c._pose_aligner.execute_action(gh)
        paths = installed_paths(c._core)
        assert len(paths) == 1
        robot, approach, goal = paths[0]
        np.testing.assert_allclose(robot, (-2.0, 1.0))
        # Last leg along the target axis: approach point 0.5 m out from the standoff
        np.testing.assert_allclose(approach, (0.5, 0.0), atol=1e-9)
        np.testing.assert_allclose(goal, (1.0, 0.0), atol=1e-9)
        c._core.loop_step.assert_called_once()
        c._publish.assert_called_once_with([0.2], [0.0], [0.0])

    def test_no_approach_leg_when_already_close(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=0.7, y=0.1, yaw=0.0)  # 0.3 m from the standoff
        gh = make_goal_handle(cancel_after=1)
        c._pose_aligner.execute_action(gh)
        assert len(installed_paths(c._core)[0]) == 2

    def test_path_is_rebuilt_only_when_the_target_moves_past_the_threshold(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=-2.0, y=0.0, yaw=0.0)
        # The streamed target shifts a little, then a lot
        targets = iter([
            TARGET,
            RobotState(x=2.05, y=0.0, yaw=math.pi),
            RobotState(x=2.5, y=0.0, yaw=math.pi),
        ])
        callback = MagicMock()
        callback.got_msg = True
        callback.get_output.side_effect = lambda **_: next(targets, None)
        c.get_callback.return_value = callback
        gh = make_goal_handle(target=None, cancel_after=3)
        c._pose_aligner.execute_action(gh)
        paths = installed_paths(c._core)
        assert len(paths) == 2
        np.testing.assert_allclose(paths[0][-1], (1.0, 0.0), atol=1e-9)
        np.testing.assert_allclose(paths[1][-1], (1.5, 0.0), atol=1e-9)

    def test_path_is_rebuilt_when_the_target_turns_past_the_threshold(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=1.0, y=0.0, yaw=1.0)  # in position, off heading
        # The streamed target turns in place: a little, then a lot. Standoff 0,
        # so the goal position never moves
        targets = iter([
            RobotState(x=1.0, y=0.0, yaw=math.pi),
            RobotState(x=1.0, y=0.0, yaw=math.pi - 0.03),
            RobotState(x=1.0, y=0.0, yaw=math.pi - 0.3),
        ])
        callback = MagicMock()
        callback.got_msg = True
        callback.get_output.side_effect = lambda **_: next(targets, None)
        c.get_callback.return_value = callback
        gh = make_goal_handle(target=None, standoff=0.0, cancel_after=3)
        c._pose_aligner.execute_action(gh)
        assert c._core.set_path.call_count == 2
        # The turn is aimed at the new heading
        assert gh.feedbacks[-1][1] == pytest.approx(-1.3)

    def test_aborts_when_the_streamed_target_goes_silent(self):
        c = make_controller_stub()
        c.config.alignment_target_timeout = 0.02
        callback = MagicMock()
        callback.got_msg = False
        c.get_callback.return_value = callback
        gh = make_goal_handle(target=None)
        result = c._pose_aligner.execute_action(gh)
        gh.abort.assert_called_once()
        assert result.success is False
        c._core.set_path.assert_not_called()

    def test_a_target_in_the_robots_frame_is_transformed_once(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=-2.0, y=0.0, yaw=0.0)
        # base_link -> map while the robot stands at x = -2
        listener = SimpleNamespace(got_transform=True, transform=TransformStamped())
        listener.transform.transform.translation.x = -2.0
        listener.transform.transform.rotation.w = 1.0
        c.get_transform_listener = MagicMock(return_value=listener)
        gh = make_goal_handle(target=RobotState(x=2.0, y=0.0, yaw=math.pi), cancel_after=3)
        gh.request.target.header.frame_id = "base_link"

        def _drive(**_):
            # The robot moves on, so would the target if it were re-transformed
            c.robot_state = RobotState(x=c.robot_state.x + 0.5, y=0.0, yaw=0.0)
            listener.transform.transform.translation.x = c.robot_state.x
            return True

        c._core.loop_step.side_effect = _drive
        c._pose_aligner.execute_action(gh)
        c.get_transform_listener.assert_called_once_with("base_link", "map")
        paths = installed_paths(c._core)
        assert len(paths) == 1
        np.testing.assert_allclose(paths[0][-1], (-1.0, 0.0), atol=1e-9)

    def test_turns_in_place_once_the_position_is_reached(self):
        c = make_controller_stub()
        # At the standoff point, 0.5 rad off the target heading
        c.robot_state = RobotState(x=1.0, y=0.0, yaw=-0.5)
        gh = make_goal_handle(cancel_after=1)
        c._pose_aligner.execute_action(gh)
        c._core.loop_step.assert_not_called()
        c._stop_robot.assert_called()
        c._publish.assert_called_once_with([0.0], [0.0], [0.5])

    def test_ackermann_succeeds_when_it_arrives_on_heading(self):
        c = make_controller_stub()
        c._robot = make_robot("ACKERMANN")
        c.robot_state = RobotState(x=1.0, y=0.0, yaw=-0.05)
        gh = make_goal_handle()
        result = c._pose_aligner.execute_action(gh)
        gh.succeed.assert_called_once()
        assert result.success is True
        c._publish.assert_not_called()

    def test_ackermann_arriving_off_heading_aborts_instead_of_turning(self):
        c = make_controller_stub()
        c._robot = make_robot("ACKERMANN")
        c.robot_state = RobotState(x=1.0, y=0.0, yaw=-0.5)
        gh = make_goal_handle()
        result = c._pose_aligner.execute_action(gh)
        gh.abort.assert_called_once()
        assert result.success is False
        assert result.orientation_error == pytest.approx(0.5)
        c._publish.assert_not_called()

    def test_an_oscillating_turn_times_out(self):
        c = make_controller_stub()
        c.config.alignment_turn_timeout = 0.02
        c.robot_state = RobotState(x=1.0, y=0.0, yaw=-0.5)
        # Every step overshoots to the other side of the heading
        c._update_state.side_effect = lambda **_: setattr(
            c, "robot_state", RobotState(x=1.0, y=0.0, yaw=-c.robot_state.yaw)
        ) if c._publish.called else None
        gh = make_goal_handle()
        result = c._pose_aligner.execute_action(gh)
        gh.abort.assert_called_once()
        assert result.success is False
        assert c._publish.call_count > 1
        assert abs(result.orientation_error) == pytest.approx(0.5)

    def test_turn_rate_stays_within_the_robots_limits(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=1.0, y=0.0, yaw=2.0)  # far off, turn the short way
        gh = make_goal_handle(cancel_after=1)
        c._pose_aligner.execute_action(gh)
        c._publish.assert_called_once_with([0.0], [0.0], [-1.0])

        c = make_controller_stub()
        c.robot_state = RobotState(x=1.0, y=0.0, yaw=-0.11)  # just outside tolerance
        gh = make_goal_handle(cancel_after=1)
        c._pose_aligner.execute_action(gh)
        c._publish.assert_called_once_with([0.0], [0.0], [0.25])

    def test_succeeds_within_both_tolerances(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=1.0, y=0.0, yaw=-0.5)
        # The robot turns: the next state read is on heading
        c._update_state.side_effect = lambda **_: setattr(
            c, "robot_state", RobotState(x=1.02, y=0.0, yaw=0.01)
        ) if c._publish.called else None
        gh = make_goal_handle()
        result = c._pose_aligner.execute_action(gh)
        gh.succeed.assert_called_once()
        assert result.success is True
        np.testing.assert_allclose(result.distance_error, 0.02, atol=1e-9)
        np.testing.assert_allclose(result.orientation_error, -0.01, atol=1e-9)
        assert c._pose_aligner.goal is None
        # Arrival is announced for whatever waits on it (e.g. a routine step)
        c.get_publisher.assert_called_once_with(TopicsKeys.REACHED_END)
        c.get_publisher.return_value.publish.assert_called_once_with(True)

    def test_core_giving_up_outside_the_tolerance_aborts(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=0.8, y=0.0, yaw=0.0)  # 0.2 m out, core says done
        c._core.reached_end.return_value = True
        gh = make_goal_handle()
        result = c._pose_aligner.execute_action(gh)
        gh.abort.assert_called_once()
        assert result.success is False
        np.testing.assert_allclose(result.distance_error, 0.2, atol=1e-9)
        c._core.loop_step.assert_not_called()
        c._publish.assert_not_called()
        c.get_publisher.assert_not_called()

    def test_drifting_out_of_tolerance_while_turning_aborts(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=1.0, y=0.0, yaw=-0.5)
        # The turn in place ends on heading but 0.15 m off the standoff
        c._update_state.side_effect = lambda **_: setattr(
            c, "robot_state", RobotState(x=1.15, y=0.0, yaw=0.0)
        ) if c._publish.called else None
        gh = make_goal_handle()
        result = c._pose_aligner.execute_action(gh)
        gh.abort.assert_called_once()
        gh.succeed.assert_not_called()
        np.testing.assert_allclose(result.distance_error, 0.15, atol=1e-9)

    def test_aborts_once_the_failure_budget_is_spent(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=-2.0, y=0.0, yaw=0.0)
        c._core.loop_step.return_value = False
        gh = make_goal_handle()
        result = c._pose_aligner.execute_action(gh)
        gh.abort.assert_called_once()
        assert result.success is False
        # The budget's worth of steps, plus the one that spends it
        assert c._core.loop_step.call_count == c.config.failure_budget + 1
        # Stopped on every one of them, nothing else published
        assert c._stop_robot.call_count >= c.config.failure_budget
        c._publish.assert_not_called()

    def test_rides_out_a_step_without_a_command(self):
        """One cloud with a return inside the braking distance costs a stopped
        tick, not the action"""
        c = make_controller_stub()
        c.robot_state = RobotState(x=-2.0, y=0.0, yaw=0.0)
        c._core.loop_step.side_effect = [False, True, True, True]
        gh = make_goal_handle(cancel_after=4)
        result = c._pose_aligner.execute_action(gh)
        gh.abort.assert_not_called()
        gh.canceled.assert_called_once()
        assert c._core.loop_step.call_count == 4
        # Commands resumed after the stopped tick
        assert c._publish.call_count == 3

    def test_cancel_mid_loop(self):
        c = make_controller_stub()
        c.robot_state = RobotState(x=-2.0, y=0.0, yaw=0.0)
        gh = make_goal_handle(cancel_after=2)
        result = c._pose_aligner.execute_action(gh)
        gh.canceled.assert_called_once()
        gh.abort.assert_not_called()
        assert result.success is False
        assert c._reached_end is True

    def test_checks_only_the_inputs_alignment_reads(self):
        c = make_controller_stub()
        gh = make_goal_handle(cancel_after=1)
        c._pose_aligner.execute_action(gh)
        checked = c.callbacks_inputs_check.call_args.kwargs["inputs_to_check"]
        # A fixed target needs no stream; the plan and vision inputs never matter
        assert checked == ["/location", "/sensor_data"]
        c.get_callback.assert_not_called()

        c = make_controller_stub()
        c.direct_sensor = False
        callback = MagicMock()
        callback.got_msg = True
        callback.get_output.return_value = TARGET
        c.get_callback.return_value = callback
        gh = make_goal_handle(target=None, cancel_after=1)
        c._pose_aligner.execute_action(gh)
        checked = c.callbacks_inputs_check.call_args.kwargs["inputs_to_check"]
        assert checked == ["/location", "/local_map", "/alignment_target"]
