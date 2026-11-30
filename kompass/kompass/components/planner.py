from typing import Any, Dict, Optional
import threading
import time
import numpy as np
from attrs import field, define

# ROS INTERFACES
from geometry_msgs.msg import PoseStamped
from kompass_core.utils.geometry import from_euler_to_quaternion
from nav_msgs.msg import Path
from std_msgs.msg import Header

# KOMPASS NAVIGATION
from kompass_core.models import Robot, RobotState
from kompass_core.vision import DepthDetector
from kompass_core.third_party.ompl.planner import OMPLGeometric
from ros_sugar.io import CameraIntrinsics

# KOMPASS INTERFACES
from kompass_interfaces.action import PlanPath as PlanPathAction
from kompass_interfaces.msg import PathTrackingError
from kompass_interfaces.srv import PathFromToFile, StartPathRecording
from kompass_interfaces.srv import PlanPath as PlanPathSrv

# KOMPASS ROS
from ..config import BaseValidators, ComponentConfig, ComponentRunType
from ..data_types import Path as KompassPath
from ..callbacks import (
    PointsOfInterestCallback,
    DetectionsCallback,
    PointCloudCallback,
)
from .ros import (
    ActionClientHandler,
    ActionReturnType,
    Topic,
    component_action,
    default_to_latched_qos,
    update_topics,
)
from .component import Component
from .defaults import (
    TopicsKeys,
    planner_allowed_inputs,
    planner_allowed_outputs,
    planner_default_inputs,
    planner_default_outputs,
)
from .utils import standoff_pose, world_state_from_pose


@define
class PlannerConfig(ComponentConfig):
    """
    Planner component config parameters
    """

    points_per_meter: int = field(
        default=10, validator=BaseValidators.in_range(min_value=1, max_value=1e9)
    )
    distance_tolerance: float = field(
        default=0.1, validator=BaseValidators.in_range(min_value=0.0, max_value=1e9)
    )
    depth_conversion_factor: float = field(
        default=1e-3, validator=BaseValidators.in_range(min_value=1e-6, max_value=1e3)
    )  # Depth conversion factor to convert depth image values to meters, default is 1e-3 for millimeters to meters
    depth_range: np.ndarray = field(
        default=np.array([0.1, 10.0], dtype=np.float32),
        validator=BaseValidators.array_shape((2,), dtype=np.float32),
        # Automatically cast incoming lists/arrays to float32
        converter=lambda x: np.array(x, dtype=np.float32),
    )
    # Separate depth input, paired with the vision goal message. Both publishers
    # must stamp with the same clock.
    vision_depth_max_age: float = field(
        default=0.2, validator=BaseValidators.in_range(min_value=0.0, max_value=1e3)
    )


class Planner(Component):
    """
    Planner Component used for path planning during navigation.

    ## Input Topics:
    - *map*: Global map used for planning, set on the planner when received. Subscribed with a reliable and transient local QoS by default, to receive a map published once (latched) even when joining later, and with whatever the map topic asks for instead.<br />
                 Default: ``` Topic(name="/map", msg_type="OccupancyGrid" qos_profile=QoSConfig(durability=qos.DurabilityPolicy.TRANSIENT_LOCAL))```
    - *location*: the robot current location.<br /> Default ```Topic(name="/odom", msg_type="Odometry")```
    - *goal_point*: 2D navigation goal point on the map.<br /> Default ``` Topic(name="/goal", msg_type="PointStamped") ```
    - *depth_camera_info*: Intrinsics of the camera behind vision goals (``PointsOfInterest`` or ``Detections``), required for those goal types.<br /> Default ``` None ```
    - *vision_depth*: Optional depth source for lifting vision goals to 3D instead of the depth embedded in their message: a depth ``Image`` aligned with the detection camera or a ``PointCloud2`` (e.g. 3D LiDAR).<br /> Default ``` None ```

    ## Outputs:
    - *plan*: Path to reach the goal point from start location.<br /> Default ``` Topic(name="/plan", msg_type="Path")```
    - *reached_end*: Flag indicating that the current planning target is reached<br /> Default ``` Topic(name="/reached_end", msg_type="Bool")```

    ## Available Run Types:
    Set directly from Planner 'run_type' property.

    - *TIMED*: Compute a new plan periodically from current location (last message received on location input Topic) to the goal location (last message received on goal_point input Topic)
    - *EVENT*: Compute a new plan from current location on every new message received on goal_point input Topic
    - *SERVER*: Offers a PlanPath ROS service and computes a new plan on every service request
    - *ACTIONSERVER*: Offers a PlanPath ROS action and continuously computes a plan once an action request is received until goal point is reached. One goal at a time: while one is being driven, a new goal is rejected, and a caller that wants to go somewhere else cancels the first (the `cancel_main_action` service, or the `cancel_main_goal` action) and then sends it


    ## Usage Example:
    ```python
        from kompass.components import Planner, PlannerConfig
        from kompass.config import ComponentRunType
        from kompass.robot import (
            RobotConfig,
            RobotType,
            RobotGeometryType,
            LinearCtrlLimits,
            AngularCtrlLimits,
        )
        import numpy as np

        # Configure your robot
        my_robot = RobotConfig(
                    model_type=RobotType.DIFFERENTIAL_DRIVE,
                    geometry_type=RobotGeometryType.CYLINDER,
                    geometry_params=np.array([0.1, 0.3]),
                    ctrl_vx_limits=LinearCtrlLimits(max_vel=1.0, max_acc=1.5, max_decel=2.5),
                    ctrl_omega_limits=AngularCtrlLimits(
                        max_omega=1.0, max_acc=2.0, max_decel=2.0, max_ang=np.pi / 3
                    ),
                )

        # Setup the planner config
        config = PlannerConfig(
            robot=my_robot,
            loop_rate=1.0
        )

        planner = Planner(component_name="planner", config=config)

        # Add rviz clicked_point as input topic
        planner.run_type = ComponentRunType.EVENT   # Can also pass a string "Event"
        goal_topic = Topic(name="/clicked_point", msg_type="PoseStamped")
        planner.inputs(goal_point=goal_topic)
    ```

    """

    def __init__(
        self,
        component_name: str,
        config_file: Optional[str] = None,
        config: Optional[PlannerConfig] = None,
        inputs: Optional[Dict[str, Topic]] = None,
        outputs: Optional[Dict[str, Topic]] = None,
        **kwargs,
    ) -> None:
        config = config or PlannerConfig()

        # Update defaults from custom topics if provided
        in_topics = (
            update_topics(planner_default_inputs, **inputs)
            if inputs
            else planner_default_inputs
        )
        out_topics = (
            update_topics(planner_default_outputs, **outputs)
            if outputs
            else planner_default_outputs
        )

        super().__init__(
            config=config,
            config_file=config_file,
            inputs=in_topics,
            outputs=out_topics,
            allowed_inputs=planner_allowed_inputs,
            allowed_outputs=planner_allowed_outputs,
            component_name=component_name,
            allowed_run_types=[
                ComponentRunType.TIMED,
                ComponentRunType.ACTION_SERVER,
                ComponentRunType.EVENT,
                ComponentRunType.SERVER,
            ],
            **kwargs,
        )

        self.config: PlannerConfig = config

        # The map is published once, and has to be received when joining later
        default_to_latched_qos(self.get_in_topic(TopicsKeys.GLOBAL_MAP))
        # Held while the planning map is set or planned on: OMPL plans without
        # the GIL, and a new map is set from the map subscriber thread
        self._map_lock = threading.Lock()

        # Client for the component's own action server, created on first use.
        self._main_action_client: Optional[ActionClientHandler] = None

        # Main service and action types of the planner component
        self.service_type = PlanPathSrv
        self.action_type = PlanPathAction
        self.main_action_name = "navigate_to_goal"

    def inputs(self, **kwargs):
        """
        Set component input streams (topics). The map input defaults to a latched QoS, as the map is published once, and keeps whatever the given topic asks for instead
        """
        super().inputs(**kwargs)
        default_to_latched_qos(self.get_in_topic(TopicsKeys.GLOBAL_MAP))

    def inspect_component(self) -> str:
        """
        Method to return a string representation of the component configuration, used for inspection and LLM-based reasoning about the component

        :return: String representation of the component configuration
        :rtype: str
        """
        base_info = super().inspect_component()
        # Get all planning algorithms
        try:
            import omplpy as ompl
            from kompass_core.third_party.ompl.config import initializePlanners

            initializePlanners()
            planners = ompl.geometric.planners.getPlanners()
            planning_algorithms = "Available planning algorithms are:\n"
            for planner_name in planners.keys():
                planning_algorithms += f"- {planner_name}\n"
        except Exception:
            planning_algorithms = "Could not retrieve available planning algorithms.\n"

        action_goal_info = (
            f"If the Run Type is ACTION_SERVER, the Planner main action server is '{self.main_action_name}'.\n"
            "To construct a goal request:\n"
            "- 'goal' is a geometry_msgs/Pose representing the target location. "
            "When the user specifies a 2D point like 'go to (-4, 4)', map the first value to goal.position.x and the second to goal.position.y. "
            "Set goal.position.z to 0.0. If no orientation is given, use the identity quaternion (x=0, y=0, z=0, w=1.0).\n"
            "- 'algorithm_name' selects the planning algorithm. Leave it empty to use the currently configured default. Or send one of the planner's available algorithms names.\n"
            "- 'end_tolerance' defines when the goal is considered reached. "
            "lateral_distance_error is in meters, orientation_error is in radians. "
            "If not specified by the user, use a reasonable default (e.g. 0.1 m, 0.1 rad).\n"
        )

        services_info = (
            "Additional ROS services:\n"
            f"- '{self.node_name}/save_plan_to_file' (PathFromToFile): Save the current plan to a JSON file. "
            "Use this after a plan has been generated or a motion has been recorded. "
            "Provide 'file_location' (directory path) and 'file_name' (the JSON file name). "
            "Calling this while recording is active will stop the recording and save the recorded path.\n"
            f"- '{self.node_name}/load_plan_from_file' (PathFromToFile): Load a previously saved plan from a JSON file and publish it to the Controller. "
            "Use this to replay or reuse a saved path without re-planning. "
            "Provide 'file_location' and 'file_name' pointing to the saved JSON file.\n"
            f"- '{self.node_name}/start_path_recording' (StartPathRecording): Start recording the robot's actual motion as a path. "
            "Use this when the user wants to teach a path by manually driving the robot or capture the executed trajectory. "
            "Provide 'recording_time_step' (seconds between recorded points, e.g. 0.1). "
            "To stop recording and save, call the save_plan_to_file service.\n"
        )

        return (
            base_info
            + "\n"
            + planning_algorithms
            + "\n"
            + action_goal_info
            + "\n"
            + services_info
        )

    def get_ros_entrypoints(self) -> Dict[str, Dict[str, Any]]:
        """Get the component ROS entry points (additional services and actions) as a dictionary."""
        entry_points = {"services": {}, "actions": {}}
        entry_points["services"].update({
            f"{self.node_name}/save_plan_to_file": PathFromToFile,
            f"{self.node_name}/load_plan_from_file": PathFromToFile,
            f"{self.node_name}/start_path_recording": StartPathRecording,
        })
        return entry_points

    def config_from_file(self, config_file: str):
        """
        Configure the planner node and the algorithm from file

        :param config_file: Path to config file (yaml, json, toml)
        :type config_file: str
        """
        super().config_from_file(config_file)
        if hasattr(self, "ompl_planner"):
            with self._map_lock:
                self.ompl_planner.configure(config_file, self.node_name)

    def init_variables(self):
        """
        Overwrites the init variables method called at Node init
        """
        self.goal: Dict[int, RobotState] = {}
        self.robot_state: Optional[RobotState] = None
        # Add TF for goal point input
        self.transform_inputs_to(TopicsKeys.GOAL_POINT, self.config.frames.world)
        # Kept if already received, the map is published once
        self.map: Optional[np.ndarray] = getattr(self, "map", None)
        self.map_data: Optional[Dict] = getattr(self, "map_data", None)
        self.reached_end: bool = False
        self._depth_image_info: Optional[CameraIntrinsics] = None

        self.__robot = Robot(
            robot_type=self.robot.model_type,
            geometry_type=self.robot_geometry_type,
            geometry_params=self.robot.geometry_params,
        )

        # Init OMPL with collision checking
        with self._map_lock:
            self.ompl_planner = OMPLGeometric(
                robot=self.__robot, log_level=self.config.core_log_level
            )
            # Set a map received before the OMPL planner was created
            if self.map is not None:
                self.ompl_planner.set_map(self.map)

        if self._config_file:
            self.config_from_file(self._config_file)

        # Path and ROS path message
        self.path = None
        self._recorded_motion = None
        self._recording_on = False
        self.ros_path = None

        self._attach_callbacks()
        self._attach_map_callback()

    def create_all_services(self):
        """
        Creates all node services
        """
        self.__save_plan_srv = self.create_service(
            PathFromToFile,
            f"{self.node_name}/save_plan_to_file",
            self._save_plan_to_file_srv_callback,
        )
        self.__load_plan_srv = self.create_service(
            PathFromToFile,
            f"{self.node_name}/load_plan_from_file",
            self._load_plan_from_file_srv_callback,
        )
        self.__record_motion_srv = self.create_service(
            StartPathRecording,
            f"{self.node_name}/start_path_recording",
            self._start_path_recording_callback,
        )
        # Call component service creation (for main service if running as a server)
        super().create_all_services()

    def destroy_all_services(self):
        """
        Destroys all node services
        """
        self.destroy_service(self.__save_plan_srv)
        self.destroy_service(self.__load_plan_srv)
        self.destroy_service(self.__record_motion_srv)
        # Call component service destruction (for main service if running as a server)
        super().destroy_all_services()

    def create_all_subscribers(self):
        super().create_all_subscribers()
        # If a vision goal input is provided -> Init the depth detector
        num_goal_inputs = self._inputs_keys.count(TopicsKeys.GOAL_POINT)
        for idx in range(num_goal_inputs):
            callback = self.get_callback(TopicsKeys.GOAL_POINT, idx)
            if isinstance(callback, PointsOfInterestCallback) or isinstance(
                callback, DetectionsCallback
            ):
                # Init the depth detector
                depth_detector = self.__setup_depth_detector()
                if not depth_detector:
                    self.get_logger().error(
                        "Failed to initialize depth detector for vision-based goals. Please ensure that the depth camera info topic is provided and the TF from depth camera to robot base can be obtained within the topic subscription timeout."
                    )
                    self.health_status.set_fail_system(
                        topic_names=[self.in_topic_name(TopicsKeys.DEPTH_CAM_INFO)]
                    )
                else:
                    self.get_logger().debug(
                        f"Setting up Depth Detector for input goals on topic {callback.input_topic.name}"
                    )
                    callback.set_depth_detector(depth_detector)
                    self.__attach_depth_source(callback)
                break

    def __attach_depth_source(self, callback) -> None:
        """Sensor fusion to point a vision goal callback at the separate depth
        input, when one is configured, so the goals are lifted with it instead of
        the depth embedded in their message"""
        depth_source = self.get_callback(TopicsKeys.VISION_DEPTH)
        if depth_source is None:
            return
        info = self._depth_image_info
        callback.set_depth_source(
            depth_source,
            self.config.vision_depth_max_age,
            img_size=np.array([info.width, info.height], dtype=np.int32),
            camera_frame=info.frame_id,
        )
        self.get_logger().info(
            f"Vision goals on '{callback.input_topic.name}' are lifted with the "
            f"depth from '{depth_source.input_topic.name}'"
        )

    @component_action(
        description={
            "type": "function",
            "function": {
                "name": "trigger_main_action_server",
                "description": "Send a navigation goal to the planner action server, which plans a path to the goal point and keeps planning until the robot reaches it. "
                "Use when the user asks the robot to go to a point on the map. Requires the planner to run as an action server.",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "goal_x": {
                            "type": "number",
                            "description": "Goal x coordinate on the map in meters.",
                        },
                        "goal_y": {
                            "type": "number",
                            "description": "Goal y coordinate on the map in meters.",
                        },
                        "goal_orientation": {
                            "type": "number",
                            "description": "Goal orientation (yaw) on the map in radians. Defaults to 0.0.",
                        },
                        "tolerance_dist": {
                            "type": "number",
                            "description": "Distance to the goal in meters within which it is reached. Defaults to 0.1.",
                        },
                        "tolerance_ori": {
                            "type": "number",
                            "description": "Orientation error in radians within which the goal is reached. Defaults to 0.1.",
                        },
                        "algorithm_name": {
                            "type": "string",
                            "description": "Planning algorithm to use. Leave empty to use the configured one.",
                        },
                    },
                    "required": ["goal_x", "goal_y"],
                },
            },
        }
    )
    def trigger_main_action_server(
        self,
        goal_x: float = 0.0,
        goal_y: float = 0.0,
        goal_orientation: float = 0.0,
        tolerance_dist: float = 0.1,
        tolerance_ori: float = 0.1,
        algorithm_name: Optional[str] = None,
        **_,
    ) -> ActionReturnType:
        """A component action to trigger the main planner action (Plan path to point until reached)

        :param goal_x: Goal x coordinate on the map (m), defaults to 0.0
        :type goal_x: float, optional
        :param goal_y: Goal y coordinate on the map (m), defaults to 0.0
        :type goal_y: float, optional
        :param goal_orientation: Goal orientation on the map (rad), defaults to 0.0
        :type goal_orientation: float, optional
        :param tolerance_dist: Distance to the goal within which it is reached (m), defaults to 0.1
        :type tolerance_dist: float, optional
        :param tolerance_ori: Orientation error within which the goal is reached (rad), defaults to 0.1
        :type tolerance_ori: float, optional
        :param algorithm_name: Planning algorithm, defaults to None (configured algorithm)
        :type algorithm_name: Optional[str], optional

        A goal already being driven is not replaced. The action server takes
        one goal at a time, and a second one is rejected rather than preempting
        the first: what the robot is doing is changed by saying so, not as a
        side effect of a new request. Cancel it first, with the
        `cancel_main_goal` action or the `<component>/cancel_main_action`
        service, and send the new point after.

        :return: If the goal was accepted by the action server, with a reason
            when it was not, including a goal already being driven
        :rtype: ActionReturnType
        """
        if self.run_type != ComponentRunType.ACTION_SERVER:
            error = f"Cannot trigger main action server for component '{self.node_name}' that is running in '{self.run_type}' execution"
            self.get_logger().error(error)
            return False, error
        try:
            if self._main_action_client is None:
                self._main_action_client = ActionClientHandler(
                    client_node=self,
                    action_name=self.main_action_name,
                    action_type=self.action_type,
                )
            action_client = self._main_action_client
            goal = self.action_type.Goal()
            goal.goal.position.x = goal_x
            goal.goal.position.y = goal_y
            goal.goal.orientation.z = float(np.sin(goal_orientation / 2.0))
            goal.goal.orientation.w = float(np.cos(goal_orientation / 2.0))
            goal.end_tolerance.lateral_distance_error = tolerance_dist
            goal.end_tolerance.orientation_error = tolerance_ori
            if algorithm_name:
                goal.algorithm_name = algorithm_name
            if not action_client.send_request(goal):
                error = f"Goal ({goal_x}, {goal_y}) was not accepted: '{self.main_action_name}' action server on '{self.node_name}' is not available or rejected it"
                self.get_logger().error(error)
                return False, error
        except Exception as e:
            error = f"Failed to trigger '{self.main_action_name}' action on '{self.node_name}': {e}"
            self.get_logger().error(error)
            self.health_status.set_fail_component()
            return False, error
        return (
            True,
            f"Goal ({goal_x}, {goal_y}) sent to '{self.main_action_name}' action server on '{self.node_name}'",
        )

    @component_action
    def go_to_standoff(
        self,
        target: PoseStamped,
        distance: float = 0.0,
        lateral_offset: float = 0.0,
        tolerance_dist: float = 0.1,
        tolerance_ori: float = 0.1,
        **_,
    ) -> ActionReturnType:
        """A component action to drive in front of a target pose (a charging
        station, a door) through the main planner action: to the pose 'distance'
        along the target's x axis, shifted 'lateral_offset' along its y axis,
        facing the target. Used to bring the robot close to a target the
        Controller then aligns with.

        :param target: Pose of the target, in any TF frame. Its x axis points out of its front
        :type target: PoseStamped
        :param distance: Distance in front of the target to drive to (m), defaults to 0.0
        :type distance: float, optional
        :param lateral_offset: Shift of the goal along the target's y axis (m), defaults to 0.0
        :type lateral_offset: float, optional
        :param tolerance_dist: Distance to the goal within which it is reached (m), defaults to 0.1
        :type tolerance_dist: float, optional
        :param tolerance_ori: Orientation error within which the goal is reached (rad), defaults to 0.1
        :type tolerance_ori: float, optional

        :return: If the goal was accepted by the action server, with a reason when it was not
        :rtype: ActionReturnType
        """
        if not target.header.frame_id:
            error = "The target pose has no frame_id -> cannot place it on the map"
            self.get_logger().error(error)
            return False, error
        target_state = world_state_from_pose(self, target)
        if target_state is None:
            error = f"The transform from '{target.header.frame_id}' to '{self.config.frames.world}' is not available yet"
            self.get_logger().error(error)
            return False, error
        goal = standoff_pose(target_state, distance, lateral_offset)
        return self.trigger_main_action_server(
            goal_x=goal.x,
            goal_y=goal.y,
            goal_orientation=goal.yaw,
            tolerance_dist=tolerance_dist,
            tolerance_ori=tolerance_ori,
        )

    def _clear_path(self, *_, **__):
        """
        Clear the last computed path
        """
        self.path = None
        # Set last path cost to inf to clear last path
        self._last_path_cost = float("inf")

    def _attach_callbacks(self):
        """
        Attaches planning method to goal_point topic callback if run_type is event based
        """
        require_cam_info = False
        num_goal_inputs = self._inputs_keys.count(TopicsKeys.GOAL_POINT)
        if self.run_type == ComponentRunType.EVENT:
            self.get_logger().info(
                "Attaching Planning Callback for Event-Based Planner Component"
            )
            for idx in range(num_goal_inputs):
                callback = self.get_callback(TopicsKeys.GOAL_POINT, idx)
                if isinstance(callback, PointsOfInterestCallback) or isinstance(
                    callback, DetectionsCallback
                ):
                    # Points of interest callback requires camera info input topic to be set
                    require_cam_info = True
                callback.on_callback_execute(
                    lambda msg, _cb=callback, _idx=idx, **__: self._plan_on_goal(
                        msg, callback=_cb, goal_index=_idx
                    )
                )
        if require_cam_info and not self.in_topic_name(TopicsKeys.DEPTH_CAM_INFO):
            raise ValueError(
                f"At least one of the goal point callbacks is a {callback.__class__.__name__} which requires depth camera info input. Please provide a topic for {TopicsKeys.DEPTH_CAM_INFO} to ensure proper functionality."
            )

    def _attach_map_callback(self):
        """
        Attaches setting the planning map to the map topic callback
        """
        map_callback = self.get_callback(TopicsKeys.GLOBAL_MAP)
        if map_callback:
            map_callback.on_callback_execute(self._set_planning_map)

    def _set_planning_map(self, output: Optional[np.ndarray], **_) -> None:
        """
        Sets a new map received on the map topic on the OMPL planner

        The map is published once, so the planner collision map is built once per map
        and not on every plan. A map received before the OMPL planner is created is
        kept and set on the planner when it is created (see init_variables)
        """
        map_data: Optional[Dict] = self.get_callback(TopicsKeys.GLOBAL_MAP).get_output(
            get_metadata=True
        )
        if output is None or not map_data:
            return
        with self._map_lock:
            self.map = output
            self.map_data = map_data
            if getattr(self, "ompl_planner", None) is None:
                return
            self.ompl_planner.set_map(output)
        self.get_logger().info(
            f"Got new map of {map_data['width']}x{map_data['height']} cells for planning"
        )

    def main_service_callback(
        self, request: PlanPathSrv.Request, response: PlanPathSrv.Response
    ):
        """
        Path planning service callback

        :param request: Path planning request containing goal location
        :type request: PlanPath.Request
        :param response: Path planning response (success and plan)
        :type response: PlanPath.Response

        :return: Path planning response
        :rtype: PlanPath.Response
        """
        # Clear any previous path
        self._clear_path()

        self._update_state()
        goal_yaw = 2 * np.arctan2(
            request.goal.orientation.z, request.goal.orientation.w
        )

        goal_state = RobotState(
            x=request.goal.position.x, y=request.goal.position.y, yaw=goal_yaw
        )

        if request.from_robot_pose:
            start_state = self.robot_state
        else:
            # Get start from request
            start_yaw = 2 * np.arctan2(
                request.start.orientation.z, request.start.orientation.w
            )
            start_state = RobotState(
                x=request.start.position.x, y=request.start.position.y, yaw=start_yaw
            )

        if start_state:
            self._plan(start_state, goal_state, publish_path=True)
        else:
            self.get_logger().warning(
                "Cannot execute planning service, robot location is unavailable"
            )
            response.success = False
            return response

        if self.path:
            response.success = True
            response.plan = self.path
        else:
            response.success = False
        return response

    def reached_point(
        self,
        goal_point: RobotState,
        tolerance: PathTrackingError,
    ) -> bool:
        """
        Checks if the current robot state is close to a given goal point

        :param goal_point: Goal point
        :type goal_point: RobotState
        :param tolerance: Tolerance to goal
        :type tolerance: PathTrackingError

        :return: If the distance to the goal is less than the given tolerance,
            and False while the robot location is unknown
        :rtype: bool
        """
        self._update_state(block=True)
        if not self.robot_state:
            # Waiting here with no end holds the goal open, and with it the
            # action server, which then refuses every goal after it
            self.get_logger().error(
                "Cannot check if goal is reached: the robot location is still "
                f"unavailable after {self.config.topic_subscription_timeout}s"
            )
            return False

        dist: float = self.robot_state.distance(goal_point)
        return dist <= tolerance.lateral_distance_error

    def main_action_callback(self, goal_handle: PlanPathAction.Goal):
        """
        Callback for the planner main action server

        :param goal_handle: Incoming action goal
        :type goal_handle: PlanPathAction.Goal

        :return: Action result
        :rtype: PlanPathAction.Result
        """
        self.get_logger().info("Executing Action to plan path...")
        # Clear any previous path
        self._clear_path()

        self._update_state()

        # Get request
        end_goal_tolerance: PathTrackingError = goal_handle.request.end_tolerance

        if end_goal_tolerance.lateral_distance_error < 0.1:
            self.get_logger().warning(
                f"Planner received a very small distance tolerance of {end_goal_tolerance.lateral_distance_error} m, which may cause the robot to oscillate and never reach the goal. Setting it to the default {self.config.distance_tolerance}"
            )
            end_goal_tolerance.lateral_distance_error = self.config.distance_tolerance

        if end_goal_tolerance.orientation_error <= 0.1:
            self.get_logger().warning(
                f"Planner received a very small orientation tolerance of {end_goal_tolerance.orientation_error} rad, which may cause the robot to oscillate and never reach the goal. Setting it to the minimum {0.1}"
            )
            end_goal_tolerance.orientation_error = 0.1

        # TODO: get planner id from the request
        # planner_id = goal_handle.request.algorithm_name

        # Set goal
        goal_yaw = 2 * np.arctan2(
            goal_handle.request.goal.orientation.z,
            goal_handle.request.goal.orientation.w,
        )

        goal_state = RobotState(
            x=goal_handle.request.goal.position.x,
            y=goal_handle.request.goal.position.y,
            yaw=goal_yaw,
        )

        # Setup response and feedback of the action
        action_feedback_msg = PlanPathAction.Feedback()

        action_result = PlanPathAction.Result()

        action_result.end_displacement = PathTrackingError()

        action_result.reached_end = False

        while not self.got_all_inputs(
            inputs_to_check=[self.in_topic_name(TopicsKeys.ROBOT_LOCATION)]
        ):
            if not goal_handle.is_active or goal_handle.is_cancel_requested:
                self._end_canceled_goal(goal_handle)
                return action_result
            self.get_logger().warning(
                f"Location input topic '{self.in_topic_name(TopicsKeys.ROBOT_LOCATION)}' is not available, waiting...",
                once=True,
            )
            time.sleep(1 / self.config.loop_rate)

        try:
            while not self.reached_point(goal_state, end_goal_tolerance):
                if not goal_handle.is_active or goal_handle.is_cancel_requested:
                    self._end_canceled_goal(goal_handle)
                    return action_result

                # Where the robot is now: a plan is made from it, and the
                # goal is judged reached against it, so it is read every tick
                self._update_state()
                if self.robot_state is None:
                    self.get_logger().warning(
                        "Cannot plan path, robot location is unavailable, waiting...",
                        once=True,
                    )
                    time.sleep(1 / self.config.loop_rate)
                    continue

                # plan a new path

                self._plan(self.robot_state, goal_state)

                action_feedback_msg.current_pose = self.__robot_state_to_pose_stamped()
                action_feedback_msg.reached_end = False

                goal_handle.publish_feedback(action_feedback_msg)
                self.get_logger().debug(f"Action Feedback: {action_feedback_msg}")
                # NOTE: using Python time directly, as ros rate sleep (from self.create_rate) was not functioning as expected
                time.sleep(1 / self.config.loop_rate)

        except Exception as e:
            self.get_logger().error(f"Action execution error - {e}")
            # The goal is over, so the plan it was driving has to go with it
            self._publish_empty_plan()
            self._forget_action_goal()
            with self._main_goal_lock:
                goal_handle.abort()
            return action_result

        # Get the displacement at the end of the path
        end_state_error: RobotState = self.robot_state - goal_state
        action_result.end_displacement.lateral_distance_error = abs(end_state_error)
        action_result.end_displacement.orientation_error = end_state_error.yaw

        action_result.reached_end = True
        self.get_logger().info(
            f"End Goal Reached with result {action_result} -> Ending Action"
        )
        self.get_publisher(TopicsKeys.REACHED_END).publish(bool(True))
        self._publish_empty_plan()
        self._forget_action_goal()

        with self._main_goal_lock:
            goal_handle.succeed()

        return action_result

    def _forget_action_goal(self) -> None:
        """Drop what an ended action goal leaves behind.

        `_update_state` runs on every tick of the action loop, and it latches
        whatever arrived on the goal point input into `self.goal`, while
        `reached_end` belongs to the input driven planning path. Neither is a
        goal the action server was given, so neither outlives one: otherwise
        the planner plans for a point nothing asked for, or refuses to plan
        because it thinks it already arrived
        """
        for idx in list(self.goal):
            callback = self.get_callback(TopicsKeys.GOAL_POINT, idx)
            if callback:
                callback.clear_last_msg()
        self.goal = dict.fromkeys(self.goal, None)
        self.reached_end = False

    def _publish_empty_plan(self) -> None:
        """Publish an empty global plan.

        How the end of a goal reaches the controller: an empty plan is the only
        thing that tells it to drop the path it is tracking, so a goal that
        ends without one leaves the robot driving to it
        """
        self.ros_path = Path()
        self.ros_path.header.frame_id = self.config.frames.world
        self.ros_path.header.stamp = self.get_ros_time()
        self.get_publisher(TopicsKeys.GLOBAL_PLAN).publish(self.ros_path)

    def _end_canceled_goal(self, goal_handle) -> None:
        """Drop the plan and report the goal canceled, when a cancel is what
        ended it. Without the report rclpy marks the goal aborted instead
        """
        self.get_logger().info("Goal Canceled")
        self._publish_empty_plan()
        self._forget_action_goal()
        with self._main_goal_lock:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()

    def _plan(
        self, start: RobotState, goal: RobotState, publish_path: bool = True
    ) -> bool:
        """
        Plans and publishes a path from current robot location to current goal
        """
        # Check if the map is available, it is set on the OMPL planner when received
        # goal_point is excluded since goal can be provided by either a topic, service call or action goal
        if self.map_data is not None:
            self.get_logger().debug(
                f"Setting planning problem with {self.ompl_planner.planner_id} from [{start.x},{start.y}] to [{goal.x}, {goal.y}] and map data {self.map_data}"
            )

            # A new map cannot be set while planning
            with self._map_lock:
                self.ompl_planner.setup_problem(
                    self.map_data,
                    start.x,
                    start.y,
                    start.yaw,
                    goal.x,
                    goal.y,
                    goal.yaw,
                )

                try:
                    # Solve the planning problem
                    path = self.ompl_planner.solve(replan=self.path is not None)
                except Exception as e:
                    self.get_logger().error(
                        f"OMPL failed to find a solution. Got exception: {e}"
                    )
                    self.health_status.set_fail_algorithm(
                        algorithm_names=[self.ompl_planner.planner_id]
                    )
                    return False

            if path:
                # OMPL reports an approximate solution the same way as an exact
                states = path.getStates()
                end = states[-1] if states else None
                if (
                    end is None
                    or float(np.hypot(end.getX() - goal.x, end.getY() - goal.y))
                    > self.config.distance_tolerance
                ):
                    self.get_logger().error(
                        f"Planner only got within "
                        f"{float(np.hypot(end.getX() - goal.x, end.getY() - goal.y)):.2f}m "
                        f"of ({goal.x:.2f}, {goal.y:.2f}) -> dropping this plan. "
                        "The goal may be unreachable, inside an obstacle or out "
                        "of the map"
                        if end is not None
                        else "Planner returned an empty path -> dropping it",
                        throttle_duration_sec=5.0,
                    )
                    return False

                # Add cost as last cost if it does not exist
                if not hasattr(self, "_last_path_cost"):
                    self._last_path_cost = self.ompl_planner.path_cost
                current_cost = self.ompl_planner.path_cost
                self.get_logger().debug(f"Got new plan with cost: {current_cost}")
                # If the current cost is less -> Update the path
                # This is to prevent publishing less optimal paths produced by sampling methods
                if current_cost <= self._last_path_cost:
                    # Simplify solution
                    self.path = path
                    self._last_path_cost = current_cost

                self.health_status.set_healthy()

            if not self.path:
                self.get_logger().error("Planner failed to find a path!")
                # Failed to find a path -> algorithm failure
                self.health_status.set_fail_algorithm(
                    algorithm_names=[self.ompl_planner.planner_id]
                )
                return False
        else:
            missing_topics = self.get_missing_inputs()
            # Failed to plan due to missing input(s)
            self.get_logger().error(
                f"Cannot plan due to missing inputs {missing_topics}"
            )
            self.health_status.set_fail_system(topic_names=missing_topics)
            return False

        # If a plan was produced publish it
        if publish_path and self.path:
            self.ros_path = Path()
            points = self.path.getStates()

            for point in points:
                ros_point = PoseStamped()
                ros_point.header = self.ros_path.header
                ros_point.pose.position.x = point.getX()
                ros_point.pose.position.y = point.getY()
                q_rot = from_euler_to_quaternion(
                    yaw=point.getYaw(), pitch=0.0, roll=0.0
                )
                ros_point.pose.orientation.z = q_rot[3]
                ros_point.pose.orientation.w = q_rot[0]
                self.ros_path.poses.append(ros_point)
            try:
                self.get_publisher(TopicsKeys.GLOBAL_PLAN).publish(
                    self.ros_path, frame_id=self.config.frames.world
                )

            except Exception as e:
                self.get_logger().error(f"Publishing exception: {e}")

        return True

    def _update_state(self, block: bool = False) -> None:
        """
        Updates all inputs
        """
        # NOTE: The map is not updated here, but when received (see _set_planning_map)
        location_callback = self.get_callback(TopicsKeys.ROBOT_LOCATION)
        if location_callback is not None:
            timeout_time = time.time() + (
                self.config.topic_subscription_timeout if block else 0.0
            )
            while True:
                # Where the robot was last seen is kept until it is seen again:
                # a tick that comes between two messages still knows where the
                # robot is, rather than losing it
                state = location_callback.get_output(
                    transformation=self.odom_tf_listener.transform
                    if self.odom_tf_listener
                    else None,
                    clear_last=True,
                )
                if state is not None:
                    self.robot_state = state
                if self.robot_state is not None or time.time() >= timeout_time:
                    break
                # Waited on, not spun on: the message being waited for arrives
                # on another thread of this node
                time.sleep(self.config.topic_try_wait_timeout)

        num_goal_inputs = self._inputs_keys.count(TopicsKeys.GOAL_POINT)
        for idx in range(num_goal_inputs):
            callback = self.get_callback(TopicsKeys.GOAL_POINT, idx)
            self.goal[idx] = callback.get_output(
                to_robot_state=True, robot_state=self.robot_state
            )

    def __setup_depth_detector(self) -> Optional[DepthDetector]:
        """Setup and configure a DepthDetector for usage with Vision-based goals"""
        if not self.in_topic_name(TopicsKeys.DEPTH_CAM_INFO):
            self.get_logger().error(
                f"Depth camera info topic '{self.in_topic_name(TopicsKeys.DEPTH_CAM_INFO)}' is not provided, cannot initialize Vision Depth Detector required for vision-based planner goals. Please provide an input topic for {TopicsKeys.DEPTH_CAM_INFO} to ensure proper functionality."
            )
            self.health_status.set_fail_system(
                topic_names=[self.in_topic_name(TopicsKeys.DEPTH_CAM_INFO)]
            )
            return None

        # The camera's mount pose is the TF of the frame its CameraInfo names
        depth_tf = self.wait_input_tf(
            TopicsKeys.DEPTH_CAM_INFO, timeout=self.config.topic_subscription_timeout
        )
        if depth_tf is None:
            self.get_logger().error(
                f"Could not get the depth camera info on '{self.in_topic_name(TopicsKeys.DEPTH_CAM_INFO)}' and its TF to the robot body frame '{self.config.frames.robot_base}'"
            )
            return None
        self._depth_image_info: Optional[CameraIntrinsics] = self.get_callback(
            TopicsKeys.DEPTH_CAM_INFO
        ).get_output()
        if not self._depth_image_info:
            self.get_logger().error(
                f"Depth camera info on '{self.in_topic_name(TopicsKeys.DEPTH_CAM_INFO)}' could not be read"
            )
            return None

        self.get_logger().info(
            f"Got Depth camera to body TF -> {self._depth_image_info} Setting up Vision Depth Detector"
        )

        detector = DepthDetector(
            depth_range=self.config.depth_range,
            camera_in_body_translation=depth_tf.translation,
            camera_in_body_rotation=depth_tf.rotation,
            focal_length=np.array([
                self._depth_image_info.fx,
                self._depth_image_info.fy,
            ])
            if self._depth_image_info
            else None,
            principal_point=np.array([
                self._depth_image_info.cx,
                self._depth_image_info.cy,
            ])
            if self._depth_image_info
            else None,
            depth_conversion_factor=self.config.depth_conversion_factor,
        )

        # External point cloud sensor
        # TODO: an organized cloud from a stereo camera (height > 1) is in the
        # camera frame and does not need the mount TF of a separate sensor;
        # when the core gains the pixel-indexed path, pass the camera pose here
        # and skip the TF wait
        if isinstance(self.get_callback(TopicsKeys.VISION_DEPTH), PointCloudCallback):
            cloud_sensor = self.wait_sensor_config(
                TopicsKeys.VISION_DEPTH,
                timeout=self.config.topic_subscription_timeout,
            )
            if cloud_sensor is None:
                self.get_logger().error(
                    f"Point cloud depth input '{self.in_topic_name(TopicsKeys.VISION_DEPTH)}' is not usable, cannot initialize the Vision Depth Detector"
                )
                return None
            detector.set_point_cloud_sensor(cloud_sensor)

        return detector

    def _plan_on_goal_core(
        self, goal_state: RobotState, goal_index: int = 0, **_
    ) -> bool:
        if (
            self.got_all_inputs(
                inputs_to_check=[self.in_topic_name(TopicsKeys.ROBOT_LOCATION)]
            )
            and not self.reached_end
        ):
            self.reached_end = self.reached_point(
                goal_state,
                PathTrackingError(
                    lateral_distance_error=self.config.distance_tolerance
                ),
            )
            if self.robot_state:
                self._plan(self.robot_state, goal_state)
                return True
            else:
                self.get_logger().error(
                    f"Cannot plan to goal {goal_state} because robot location is unavailable"
                )
                self.health_status.set_fail_system(
                    topic_names=[self.in_topic_name(TopicsKeys.ROBOT_LOCATION)]
                )
                return False
        elif self.reached_end:
            self.get_logger().info("Goal Reached!")
            self.get_publisher(TopicsKeys.REACHED_END).publish(bool(True))
            self.reached_end = False
            self.goal[goal_index] = None
            self._clear_path()
            # Publish empty path to clear the plan in any subscribers
            path = Path()
            path.header.frame_id = self.config.frames.world
            path.header.stamp = self.get_ros_time()
            self.get_publisher(TopicsKeys.GLOBAL_PLAN).publish(path)
            return True
        return False

    def _plan_on_goal(self, msg, *, callback=None, goal_index: int = 0, **_) -> None:
        """
        Generate a new plan on a msg published to goal_point topic

        :param msg: Goal point topic message (PointStamped, PoseStamped, Detections2D, Trackings, etc.)
        :param callback: Callback that produced the message, used to convert the
            raw msg to a RobotState via its get_output(to_robot_state=True, ...)
            contract. If None, falls back to msg.point field access.
        :param goal_index: Index of the goal_point input when multiple are
            configured; used to key into self.goal[...] inside _plan_on_goal_core.
        """
        # Clear any previous path
        self._clear_path()

        self._update_state()

        if callback is not None:
            goal_state: Optional[RobotState] = callback.get_output(
                to_robot_state=True, robot_state=self.robot_state
            )
        else:
            goal_state = RobotState(x=msg.point.x, y=msg.point.y)

        if not goal_state:
            self.get_logger().error(
                "Could not extract goal state from incoming goal message"
            )
            return

        if not self._plan_on_goal_core(goal_state, goal_index=goal_index):
            # Robot location not known -> cannot plan
            self.get_logger().error(
                f"Got goal point {goal_state} but cannot plan. Robot location is not known"
            )
            self.health_status.set_fail_system(
                topic_names=[self.in_topic_name(TopicsKeys.ROBOT_LOCATION)]
            )

    def _execution_step(self):
        """
        Main execution of the component, executed at each timer tick with rate 'loop_rate' from config
        """
        self._update_state(block=True)

        if (
            self.run_type == ComponentRunType.TIMED
            and any(self.goal.values())
            and self.robot_state
            and not self.reached_end
        ):
            for idx, goal_state in self.goal.items():
                self.get_logger().debug(f"Planning for goal {idx}: {goal_state}")
                self._plan_on_goal_core(goal_state, goal_index=idx)
        else:
            self.get_logger().debug(
                f"No planning executed for current step:\nGoal: {self.goal}, robot_state: {self.robot_state}, reached_end: {self.reached_end}",
                throttle_duration_sec=30.0,
            )

    # SERVICES CALLBACKS
    def _start_path_recording_callback(
        self, request: StartPathRecording.Request, response: StartPathRecording.Response
    ) -> StartPathRecording.Response:
        """Method executed on a new StartPathRecording incoming request

        :param request: Path recording service request
        :type request: StartPathRecording.Request
        :param response: Path recording service response
        :type response: StartPathRecording.Response
        :return: Updated path recording service response
        :rtype: StartPathRecording.Response
        """
        self.get_logger().info("RECEIVED RECORDING PATH FROM MOTION SERVICE REQUEST")
        self._update_state(block=True)
        if self.robot_state:
            self._recorded_motion = Path()
            self._recorded_motion.header.frame_id = self.config.frames.world
            self._recording_on = True
            recording_step = max(
                request.recording_time_step, 1e-3
            )  # Step should be greater than zero
            self.__motion_recording_timer = self.create_timer(
                recording_step,
                self.__record_new_point_callback,
            )
            response.started_recording = True
            response.message = (
                f"Started recording motion from odom topic {TopicsKeys.ROBOT_LOCATION}"
            )
        else:
            self._recorded_motion = None
            self._recording_on = False
            response.started_recording = False
            response.message = f"Cannot start recording. Location not available on topic: {TopicsKeys.ROBOT_LOCATION}"
            self.get_logger().info(f"Cannot record returning {response}")
        return response

    def __robot_state_to_pose_stamped(self) -> PoseStamped:
        new_pose = PoseStamped()
        new_pose.header = Header()
        new_pose.header.frame_id = self.config.frames.world
        new_pose.header.stamp = self.get_ros_time()
        new_pose.pose.position.x = float(self.robot_state.x)
        new_pose.pose.position.y = float(self.robot_state.y)
        new_pose.pose.orientation.z = float(np.sin(self.robot_state.yaw / 2))
        new_pose.pose.orientation.w = float(np.cos(self.robot_state.yaw / 2))
        return new_pose

    def __record_new_point_callback(self):
        """Timer callback to record new motion point while recording is on"""
        if not self._recording_on:
            self.destroy_timer(self.__motion_recording_timer)
            return
        self._update_state(block=True)
        new_pose = self.__robot_state_to_pose_stamped()
        self._recorded_motion.poses.append(new_pose)

    def _save_plan_to_file_srv_callback(
        self, request: PathFromToFile.Request, response: PathFromToFile.Response
    ) -> PathFromToFile.Response:
        """
        Saves current plan to JSON file if the plan is available

        :param request: ROS service request
        :type request: PathFromToFile.request
        :param response: ROS service response
        :type response: PathFromToFile.response
        :return: Response
        :rtype: PathFromToFile.response
        """
        self.get_logger().info("RECEIVED SAVE PATH SERVICE REQUEST")
        # If planning and recording is happening simultaneously -> will save the recorded motion
        if self._recording_on:
            path = self._recorded_motion
        else:
            # If no recording is on -> save the planned path
            path = self.ros_path

        if path:
            self.get_logger().info(f"Saving path of {len(path.poses)} points")
            try:
                KompassPath.to_json(
                    path, json_file=f"{request.file_location}/{request.file_name}"
                )
            except Exception as e:
                self.get_logger().error(
                    f"Failed to save path to {request.file_location}/{request.file_name}: {e}"
                )
                response.path_length = 0.0
                response.path_num_points = 0
                return response

            # Log saved path and return service response
            self.get_logger().info(
                f"Path saved to {request.file_location}/{request.file_name}"
            )
            response.path_length = KompassPath.length(path)
            response.path_num_points = len(path.poses)

            if self._recording_on:
                self._recording_on = False
                self._recorded_motion = None

        else:
            self.get_logger().warning("No plan or motion points are available to save")

            # Return response with empty path of length zero
            response.path_length = 0.0
            response.path_num_points = 0

        return response

    def _load_plan_from_file_srv_callback(
        self, request: PathFromToFile.Request, response: PathFromToFile.Response
    ) -> PathFromToFile.Response:
        """
        Loads ROS path message from json file

        :param request: ROS service request
        :type request: PathFromToFile.request
        :param response: ROS service response
        :type response: PathFromToFile.response
        :return: Response
        :rtype: PathFromToFile.response
        """
        self.get_logger().info("RECEIVED LOAD PATH SERVICE REQUEST")
        path = KompassPath.from_json(f"{request.file_location}/{request.file_name}")
        if path:
            self.ros_path = path
            # Log saved path and return service response
            self.get_logger().info(
                f"Path loaded from {request.file_location}/{request.file_name}"
            )
            response.path_num_points = len(self.ros_path.poses)
            response.path_length = KompassPath.length(self.ros_path)

            self.get_publisher(TopicsKeys.GLOBAL_PLAN).publish(
                self.ros_path, frame_id=self.ros_path.header.frame_id
            )

        else:
            self.get_logger().warning("Invalid file -> No plan is loaded")

            # Return response with empty path of length zero
            response.path_length = 0.0
            response.path_num_points = 0

        return response
