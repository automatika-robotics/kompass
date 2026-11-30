"""Pose alignment helper for the Controller component.

Aligns the robot at a standoff in front of a target pose: a charger's post
pair, a stair edge, an elevator door. The target is a pose
given once in the action goal or streamed on the
``alignment_target`` input (a detector).

The helper owns a DWA follower of its own, built from the robot config with
the robot's declared motion model. The core follower drives the robot along a short
path to the standoff point and judges arrival by position alone, so the final
turn to the target heading is done here. An Ackermann robot cannot turn in
place: its heading has to come from the approach leg, and arriving off the
heading fails the action.
"""

from __future__ import annotations

import math
import time
from typing import TYPE_CHECKING, Optional, Tuple

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from kompass_core.control import ControllersID, ControllerType
from kompass_core.models import RobotState, RobotType
from kompass_core.utils.geometry import convert_to_plus_minus_pi
from kompass_interfaces.action import AlignToPose

from ._modes import ControllerMode
from .defaults import TopicsKeys
from .utils import standoff_pose, world_state_from_pose

if TYPE_CHECKING:
    from .controller import Controller


class PoseAligner:
    """Owns the pose alignment lifecycle for a Controller component in alignment mode."""

    def __init__(self, component: "Controller") -> None:
        self._component = component
        self._controller: Optional[ControllerType] = None
        self._tolerances = (0.0, 0.0)
        self._model: Optional[RobotType] = None
        # Standoff pose the core is driving to, in the world frame
        self._goal: Optional[RobotState] = None
        self._target: Optional[RobotState] = None

    # ------------------------------------------------------------------
    # Public API consumed by the Controller component
    # ------------------------------------------------------------------

    @property
    def goal(self) -> Optional[RobotState]:
        """The standoff pose being driven to, while an action runs."""
        return self._goal

    def setup(self, distance_tolerance: float, orientation_tolerance: float) -> bool:
        """Build the core DWA follower, or keep the one built for the same
        tolerances. The core reads its goal tolerances at construction, so a
        goal that changes them gets a fresh follower."""
        cmp = self._component
        tolerances = (distance_tolerance, orientation_tolerance)
        if self._controller is not None and tolerances == self._tolerances:
            return True

        robot = cmp._robot
        model = robot.robot_type
        if model == RobotType.ACKERMANN:
            # The heading comes from the approach leg, which needs room for
            # the tightest turn the steering allows
            max_ang = cmp.robot_ctrl_limits.omega_limits.max_ang
            turning_radius = (
                robot.wheelbase / math.tan(max_ang) if max_ang > 0.0 else 0.0
            )
            if cmp.config.alignment_approach_distance < 2 * turning_radius:
                cmp.get_logger().warning(
                    f"Pose alignment approach distance {cmp.config.alignment_approach_distance} m "
                    f"is shorter than twice the ACKERMANN turning radius ({turning_radius:.2f} m); "
                    "the robot cannot turn in place and may arrive off the target heading"
                )
        mount_pose = cmp._scan_mount_pose_kwargs()
        if mount_pose is None:
            cmp.get_logger().error(
                "The laser scan mount pose is not available yet -> cannot set up the "
                "pose alignment follower"
            )
            return False
        overrides = dict(mount_pose)
        # A zero tolerance falls back to default values
        if distance_tolerance > 0.0:
            overrides["goal_dist_tolerance"] = distance_tolerance
        if orientation_tolerance > 0.0:
            overrides["goal_orientation_tolerance"] = orientation_tolerance
        self._controller = cmp._make_core_controller(
            ControllersID.DWA, robot, **overrides
        )
        self._tolerances = tolerances
        self._model = model
        # The robot cannot turn slower than min_omega
        per_step = cmp.robot_ctrl_limits.omega_limits.min_omega / cmp.config.loop_rate
        heading_tolerance = self._controller._config.goal_orientation_tolerance
        if per_step > 2 * heading_tolerance:
            cmp.get_logger().warning(
                f"The smallest turn rate moves {per_step:.3f} rad per control step, more than "
                f"twice the {heading_tolerance} rad heading tolerance: the final turn cannot "
                "settle and will time out"
            )
        cmp.get_logger().info(
            f"Pose alignment follower is set up with the '{model.name}' motion model"
        )
        return True

    def _setup_action_execution(self, goal_handle) -> Tuple[bool, bool]:
        """Confirm that all inputs are ready for the action execution

        :param goal_handle: _description_
        :type goal_handle: _type_
        :return: success, fixed_target
        :rtype: bool, bool
        """
        cmp = self._component
        request = goal_handle.request
        self._goal = None
        self._target = None

        fixed_target = bool(request.target.header.frame_id)
        if not fixed_target and not cmp.in_topic_name(TopicsKeys.ALIGNMENT_TARGET):
            cmp.get_logger().error(
                "The goal carries no target pose and no "
                f"'{TopicsKeys.ALIGNMENT_TARGET}' input is set -> ABORTING ACTION"
            )
            return (False, fixed_target)

        if not self.setup(request.distance_tolerance, request.orientation_tolerance):
            cmp.get_logger().error("Could not initialize controller -> ABORTING ACTION")
            return (False, fixed_target)

        # Required inputs for alignment
        needed = [
            cmp.in_topic_name(TopicsKeys.ROBOT_LOCATION),
            cmp.in_topic_name(
                TopicsKeys.SPATIAL_SENSOR if cmp.direct_sensor else TopicsKeys.LOCAL_MAP
            ),
        ]
        if not fixed_target:
            needed.append(cmp.in_topic_name(TopicsKeys.ALIGNMENT_TARGET))
        if not cmp.callbacks_inputs_check(inputs_to_check=needed):
            cmp.get_logger().error(
                "Requested action inputs are not available -> ABORTING ACTION"
            )
            return (False, fixed_target)

        return (True, fixed_target)

    def execute_action(self, goal_handle) -> AlignToPose.Result:
        """Run the alignment action to completion."""
        cmp = self._component
        cmp._reached_end = False
        request = goal_handle.request
        feedback = AlignToPose.Feedback()
        result = AlignToPose.Result()

        success, fixed_target = self._setup_action_execution(goal_handle)

        if not success:
            return self._terminate_action(goal_handle, result, "abort")

        distance_tolerance = self._controller._config.goal_dist_tolerance
        orientation_tolerance = self._controller._config.goal_orientation_tolerance
        timeout = cmp.config.alignment_target_timeout
        target_seen = time.time()
        turning = False
        step = 1 / cmp.config.loop_rate

        cmp.get_logger().info(
            f"Starting alignment to the target pose with {distance_tolerance} m and {orientation_tolerance} rad tolerances"
        )

        failed_steps = 0
        while (
            cmp.config._mode == ControllerMode.POSE_ALIGNMENT and not cmp._reached_end
        ):
            if not goal_handle.is_active or goal_handle.is_cancel_requested:
                cmp.get_logger().info("Pose Alignment Action Canceled!")
                return self._terminate_action(goal_handle, result, "cancel")

            cmp._update_state(block=False)
            if fixed_target:
                # Transformed once: a target given in the robot's frame must
                # not ride along with the robot
                if self._target is None:
                    self._target = self._fixed_target(request.target)
                target = self._target
            else:
                target = self._streamed_target()
                if target is not None:
                    self._target = target
            cmp.get_logger().info(
                f"Target pose: {target}, Robot pose: {cmp.robot_state}, Goal pose: {self._goal}"
            )
            if target is not None:
                target_seen = time.time()
            elif time.time() - target_seen > timeout:
                cmp.get_logger().error(
                    f"No alignment target for {timeout}s -> ABORTING ACTION"
                )
                return self._terminate_action(goal_handle, result, "abort")

            if (
                self._target is None
                or cmp.robot_state is None
                or not cmp._update_sensor_data()
            ):
                cmp.get_logger().warning(
                    "Waiting for the target, the robot state and the obstacle input...",
                    throttle_duration_sec=5.0,
                )
                time.sleep(step)
                continue

            goal = standoff_pose(
                self._target, request.standoff_distance, request.lateral_offset
            )
            cmp.get_logger().info(f"Standoff pose: {goal}")
            # Rebuilt once the standoff pose has drifted half a tolerance
            if (
                self._goal is None
                or goal.distance(self._goal) > distance_tolerance / 2
                or abs(convert_to_plus_minus_pi(goal.yaw - self._goal.yaw))
                > orientation_tolerance / 2
            ):
                self._install_path(goal)
                turning = False

            robot = cmp.robot_state
            distance_error = robot.distance(self._goal)
            orientation_error = convert_to_plus_minus_pi(self._goal.yaw - robot.yaw)
            feedback.distance_error = float(distance_error)
            feedback.orientation_error = float(orientation_error)
            goal_handle.publish_feedback(feedback)

            if not turning:
                if distance_error <= distance_tolerance:
                    # Position done: the core judges arrival by position alone
                    cmp._stop_robot()
                    turning = True
                    turn_started = time.time()
                elif self._controller.reached_end():
                    # Past the standoff and moving away: the core gives the goal up
                    return self._abort_off_position(
                        goal_handle, result, distance_error, distance_tolerance
                    )
                else:
                    with cmp._core_lock:
                        found = self._controller.loop_step(
                            current_state=robot,
                            debug=cmp.config.debug,
                            **cmp._core_obstacle_kwargs(),
                        )
                        if found:
                            commands = (
                                self._controller.linear_x_control,
                                self._controller.linear_y_control,
                                self._controller.angular_control,
                            )
                    if found:
                        failed_steps = 0
                        cmp._publish(*commands)
                    else:
                        # Usually one cloud with a return inside the braking
                        # distance: stop and ride it out within the budget
                        failed_steps += 1
                        cmp._stop_robot()
                        if failed_steps > cmp.config.failure_budget:
                            cmp.get_logger().error(
                                "Pose alignment follower could not compute a command "
                                f"for {failed_steps} steps -> ABORTING ACTION"
                            )
                            return self._terminate_action(goal_handle, result, "abort")

            if turning:
                if abs(orientation_error) <= orientation_tolerance:
                    if distance_error > distance_tolerance:
                        # Drifted out while turning in place
                        return self._abort_off_position(
                            goal_handle, result, distance_error, distance_tolerance
                        )
                    cmp.get_logger().info("Aligned to the target pose")
                    return self._terminate_action(goal_handle, result, "succeed")
                if self._model == RobotType.ACKERMANN:
                    cmp.get_logger().error(
                        f"Arrived {orientation_error:.2f} rad off the target heading and an "
                        "ACKERMANN robot cannot turn in place -> ABORTING ACTION"
                    )
                    return self._terminate_action(goal_handle, result, "abort")
                if time.time() - turn_started > cmp.config.alignment_turn_timeout:
                    cmp.get_logger().error(
                        f"The final turn did not settle within {cmp.config.alignment_turn_timeout}s "
                        f"(heading error {orientation_error:.3f} rad) -> ABORTING ACTION"
                    )
                    return self._terminate_action(goal_handle, result, "abort")
                cmp._publish([0.0], [0.0], [self._turn_rate(orientation_error)])

            time.sleep(step)

        cmp.get_logger().warning("Ending pose alignment action")
        return self._terminate_action(goal_handle, result, "abort")

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _fixed_target(self, target: PoseStamped) -> Optional[RobotState]:
        """The goal's own target pose in the world frame, or None until its TF is known."""
        cmp = self._component
        state = world_state_from_pose(cmp, target)
        if state is None:
            cmp.get_logger().warning(
                f"Waiting for the transform from '{target.header.frame_id}' to "
                f"'{cmp.config.frames.world}'...",
                throttle_duration_sec=5.0,
            )
        return state

    def _streamed_target(self) -> Optional[RobotState]:
        """The newest pose on the alignment target input in the world frame, or
        None when none arrived since the last read."""
        cmp = self._component
        callback = cmp.get_callback(TopicsKeys.ALIGNMENT_TARGET)
        if callback is None or not callback.got_msg:
            return None
        deliverable, transform = cmp.resolve_input_tf(TopicsKeys.ALIGNMENT_TARGET)
        if not deliverable:
            cmp.get_logger().warning(
                f"Alignment target is published in the '{callback.frame_id}' frame "
                f"but its transform to '{cmp.config.frames.world}' is not available",
                throttle_duration_sec=5.0,
            )
            return None
        # Cleared on reading, so a stale target is told apart from a fresh one
        return callback.get_output(transformation=transform, clear_last=True)

    def _install_path(self, goal: RobotState) -> None:
        """Hand the core a path from the robot to the standoff pose. The last
        leg runs along the target's axis when the robot is far enough out, so
        the follower's cross-track control lines the robot up on it."""
        cmp = self._component
        robot = cmp.robot_state
        approach = cmp.config.alignment_approach_distance
        waypoints = [robot]
        if approach > 0.0 and robot.distance(goal) > approach:
            # Same pose as the goal, pushed out along the axis
            waypoints.append(standoff_pose(goal, -approach, 0.0))
        waypoints.append(goal)

        path = Path()
        path.header.frame_id = cmp.config.frames.world
        for point in waypoints:
            pose = PoseStamped()
            pose.header.frame_id = path.header.frame_id
            pose.pose.position.x = float(point.x)
            pose.pose.position.y = float(point.y)
            pose.pose.orientation.z = math.sin(goal.yaw / 2)
            pose.pose.orientation.w = math.cos(goal.yaw / 2)
            path.poses.append(pose)
        with cmp._core_lock:
            self._controller.set_path(global_path=path)
        self._goal = goal
        cmp.get_logger().info(
            f"Aligning to the standoff pose {goal} through {len(waypoints) - 1} leg(s)"
        )

    def _turn_rate(self, orientation_error: float) -> float:
        """In-place turn toward the goal heading: proportional to the error,
        no slower than the robot's smallest turn rate, no faster than its largest."""
        limits = self._component.robot_ctrl_limits.omega_limits
        rate = min(max(abs(orientation_error), limits.min_omega), limits.max_omega)
        return math.copysign(rate, orientation_error)

    def _abort_off_position(
        self,
        goal_handle,
        result: AlignToPose.Result,
        distance_error: float,
        tolerance: float,
    ) -> AlignToPose.Result:
        """Abort an alignment that ended out of position: the follower cannot
        close a gap it has driven past, and the robot cannot creep."""
        self._component.get_logger().error(
            f"Alignment ended {distance_error:.2f} m from the standoff pose, outside the "
            f"{tolerance} m tolerance -> ABORTING ACTION"
        )
        return self._terminate_action(goal_handle, result, "abort")

    def _terminate_action(
        self, goal_handle, result: AlignToPose.Result, status: str
    ) -> AlignToPose.Result:
        """Finalize the action (succeed/abort/cancel), stop the robot, reset state."""
        cmp = self._component
        result.success = status == "succeed"
        if self._goal is not None and cmp.robot_state is not None:
            result.distance_error = float(cmp.robot_state.distance(self._goal))
            result.orientation_error = float(
                convert_to_plus_minus_pi(self._goal.yaw - cmp.robot_state.yaw)
            )
        with cmp._main_goal_lock:
            if status == "cancel" and goal_handle.is_cancel_requested:
                goal_handle.canceled()
            elif status == "succeed":
                goal_handle.succeed()
            elif goal_handle.is_active:
                goal_handle.abort()
        cmp._reached_end = True
        self._goal = None
        self._target = None
        cmp._stop_robot()
        if result.success:
            # Told once the robot is stopped, so a waiting step moves on from a standstill
            cmp.get_publisher(TopicsKeys.REACHED_END).publish(True)
        return result
