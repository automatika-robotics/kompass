import time
import json
from typing import Dict, List, Optional, Union, Tuple
from ros_sugar.core import ComponentFallbacks, BaseComponent
from ros_sugar.tf import TFListener
from tf2_ros import TransformStamped
from ros_sugar.io import Publisher, AllowedTopics

from ..callbacks import GenericCallback
from ..config import ComponentConfig, RobotConfig, ComponentRunType
from .ros import Topic, update_topics
from itertools import groupby
from .defaults import TopicsKeys
from kompass_core import set_logging_level
from kompass_cpp.types import PointFieldType, SensorConfig

# The runtime counterparts of the robot description: the C++ library defines
# these, the description in Sugarcoat declares them, and this module is where
# the two are matched up
from kompass_core.models import (
    AngularCtrlLimits as CoreAngularCtrlLimits,
    LinearCtrlLimits as CoreLinearCtrlLimits,
    RobotCtrlLimits,
    RobotGeometry,
)


def _parse_from_topics_dict(
    topics_dict: Dict[TopicsKeys, Union[Topic, List[Topic], None]],
) -> Tuple[List[TopicsKeys], List[Optional[Topic]]]:
    """Parse the topics dictionary into a list of topics for compatibility with ros_sugar

    :param topics_dict: Dictionary of key names and Topics
    :type topics_dict: Dict[str, Union[Topic, List[Topic]]]
    :return: Parsed keys and values
    :rtype: Tuple[List[str], List[Topic]]
    """
    keys_list = []
    values_list = []

    for key, value in topics_dict.items():
        if isinstance(value, List):
            keys_list.extend([key] * len(value))
            values_list.extend(value)
        else:
            keys_list.append(key)
            values_list.append(value)
    return (keys_list, values_list)


def _parse_to_topics_dict(
    keys: List[TopicsKeys], values: List[Optional[Topic]]
) -> Dict[TopicsKeys, Union[Topic, None, List[Topic]]]:
    """Parse the topics key names and values into a dictionary

    :param keys: Topics key names (can have duplicate keys if the same key accepts a set of topics)
    :type keys: List[str]
    :param values: Topics values
    :type values: List[Topic]
    :return: Parsed dictionary
    :rtype: Dict[str, Union[Topic, List[Topic]]]
    """
    grouped_dict: Dict[TopicsKeys, Union[Topic, None, List[Topic]]] = {}
    for key, group in groupby(zip(keys, values)):
        values = [v for _, v in group]
        # If multiple values, store as a list
        if len(values) == 1:
            if not grouped_dict.get(TopicsKeys(key[0])):
                grouped_dict[TopicsKeys(key[0])] = values[0]
            elif isinstance(grouped_dict[TopicsKeys(key[0])], list):
                # Already has a value -> store as a list
                grouped_dict[TopicsKeys(key[0])].append(values[0])
            else:
                # Already has a value -> store as a list
                grouped_dict[TopicsKeys(key[0])] = [
                    grouped_dict[TopicsKeys(key[0])],
                    values[0],
                ]
        else:
            if not grouped_dict.get(TopicsKeys(key[0])):
                grouped_dict[TopicsKeys(key[0])] = [val for val in values if val]
            elif isinstance(grouped_dict[TopicsKeys(key[0])], list):
                # Already has a list -> append values
                grouped_dict[TopicsKeys(key[0])].extend([val for val in values if val])
            else:
                # Already has a value -> store as a list
                grouped_dict[TopicsKeys(key[0])] = [
                    grouped_dict[TopicsKeys(key[0])],
                    *[val for val in values if val],
                ]
    return grouped_dict


class Component(BaseComponent):
    """
    Component is the main execution entity in Kompass, every Component is equivalent to a ROS2 Lifecycle Node.

    A Component requires a set of input and/or output topic(s). All the functionalities implemented in ROS2 nodes can be implemented in the Component. Inputs/Outputs are attrs classes with the attribute name representing a unique input/output key name and the value equal to the Topic.
    - Example:
        ```python
            from kompass.topic import Topic, create_topics_config
            from kompass.components.component import Component

            NewTopicsClass = create_topics_config(
                                "ClassName",
                                input_1=Topic(name="/plan", msg_type="Path"),
                                input_2=Topic(name="/location", msg_type="Odometry"),
                            )
            inputs = NewTopicsClass()
            my_component = Component(component_name='my_node', inputs=inputs)
        ```

    Components in Kompass can be defined to accept only restricted types of inputs/outputs to help lock the functionality of a specific Component implementation.
    - Example:
        ```python
            from kompass.topic import AllowedTopic, RestrictedTopicsConfig

            class AllowedInputs(RestrictedTopicsConfig):
                PLAN = AllowedTopic(key="input_1", types=["Path"])
                LOCATION = AllowedTopic(key="input_2", types=["Odometry", "PoseStamped", "Pose"])

            my_component = Component(component_name='my_node', allowed_inputs=AllowedInputs)
        ```
    """

    def __init__(
        self,
        component_name: str,
        config: Optional[ComponentConfig] = None,
        config_file: Optional[str] = None,
        inputs: Optional[Dict[TopicsKeys, Union[Topic, List[Topic], None]]] = None,
        outputs: Optional[Dict[TopicsKeys, Union[Topic, List[Topic], None]]] = None,
        fallbacks: Optional[ComponentFallbacks] = None,
        allowed_inputs: Optional[Dict[str, AllowedTopics]] = None,
        allowed_outputs: Optional[Dict[str, AllowedTopics]] = None,
        allowed_run_types: Optional[List[ComponentRunType]] = None,
        callback_group=None,
        **kwargs,
    ):
        """
        Init a Component

        :param node_name: _description_
        :type node_name: str
        :param config: Configuration parameters, defaults to None
        :type config: Optional[ComponentConfig], optional
        :param config_file: Path to a configuration file (yaml, json, toml), defaults to None
        :type config_file: Optional[str], optional
        :param inputs: Component Inputs, defaults to None
        :type inputs: Optional[BaseAttrs], optional
        :param outputs: Component Outputs, defaults to None
        :type outputs: Optional[BaseAttrs], optional
        :param fallbacks: Fallback actions to be executed by the component when a failure is detected, defaults to None
        :type fallbacks: Optional[ComponentFallbacks], optional
        :param allowed_inputs: Restricted component inputs, defaults to None
        :type allowed_inputs: Optional[RestrictedTopicsConfig], optional
        :param allowed_outputs: Restricted component outputs, defaults to None
        :type allowed_outputs: Optional[RestrictedTopicsConfig], optional
        :param callback_group: Main callback group used in the component, defaults to None
        :type callback_group: _type_, optional
        """
        # NOTE: Unlike the parent Sugarcoat, KOMPASS has key names for all inputs/outputs (see TopicsKeys in defaults). Each key can be linked to one stream(input/output) or multiple.
        # KOMPASS can also have some input/output values to be None (therefore no stream will be created).
        # For these reasons, the lists used in Sugarcoat to maintain the set of inputs and the set of outputs are not enough (self.in_topics, self.out_topics)
        # Here we add a list to keep the topic keys self._inputs_keys, this list will have the same key name duplicated for the number of topics available.
        # We also add a corresponding list of topics which can have None values.
        # The parent (self.in_topics, self.out_topics) will remain the same
        # For example: a component accept 3 SPATIAL_SENSOR topics and 1 LOCATION topics -> self._inputs_keys = ["sensor_data", "sensor_data", "sensor_data", "location"]
        (self._inputs_keys, self._inputs_list) = (
            _parse_from_topics_dict(inputs) if inputs else ([], [])
        )
        (self._outputs_keys, self._outputs_list) = (
            _parse_from_topics_dict(outputs) if outputs else ([], [])
        )

        self.__allowed_inputs: Optional[Dict[str, AllowedTopics]] = allowed_inputs
        self.__allowed_outputs: Optional[Dict[str, AllowedTopics]] = allowed_outputs

        # Allowed run types (defaults to all types)
        if allowed_run_types:
            self.__allowed_run_types = allowed_run_types + [
                runtype.value for runtype in allowed_run_types
            ]
        else:
            self.__allowed_run_types = ComponentRunType.values() + list(
                ComponentRunType
            )

        # Remove None values from topics before sending to sugarcoat
        inputs_list: List[Topic] = [topic for topic in self._inputs_list if topic]
        outputs_list: List[Topic] = [topic for topic in self._outputs_list if topic]

        self.config: ComponentConfig = config or ComponentConfig()

        super().__init__(
            component_name=component_name,
            config=self.config,
            config_file=config_file,
            inputs=inputs_list,
            outputs=outputs_list,
            callback_group=callback_group,
            enable_health_broadcast=True,
            fallbacks=fallbacks,
            **kwargs,
        )

    def custom_on_configure(self):
        """
        Component custom configuration method to set the core debug level
        """
        super().custom_on_configure()
        # Set logging level for kompass_core
        set_logging_level(self.config.core_log_level)

    @property
    def robot(self) -> RobotConfig:
        """
        Getter of robot config

        Every Kompass component reasons about the robot's body -- its size for
        collision checking, its velocity envelope for control -- so a missing
        robot config is an error rather than something to default around.

        :return: Robot configuration
        :rtype: RobotConfig
        :raises ValueError: If no robot configuration has been set
        """
        if self.config.robot is None:
            raise ValueError(
                f"Component '{self.node_name}' requires a robot configuration but "
                "none is set. Provide one in the recipe, either for the whole stack "
                "with 'launcher.robot = RobotConfig(...)', for this component with "
                f"'{self.node_name}.config.robot = RobotConfig(...)', or by attaching "
                "a robot plugin that supplies it."
            )
        return self.config.robot

    @robot.setter
    def robot(self, config: RobotConfig):
        """
        Setter of robot configuration

        :param config: Robot configuration
        :type config: RobotConfig
        """
        self.config.robot = config

    @property
    def robot_geometry_type(self) -> RobotGeometry.Type:
        """
        Getter of the robot geometry as the type the algorithms take

        The description carries the geometry as a plain name, since Sugarcoat
        does no geometry math. The algorithms take the type the C++ library
        defines, so convert on the way in.

        :return: Robot geometry type
        :rtype: RobotGeometry.Type
        """
        return RobotGeometry.from_str(self.robot.geometry_type)

    @property
    def robot_ctrl_limits(self) -> RobotCtrlLimits:
        """
        Getter of the robot velocity envelope as the type the algorithms take

        Counterpart of ``robot_geometry_type`` for the control limits: the
        description declares them, the C++ library enforces them, and this is
        the one place the two are matched up.

        :return: Robot control limits
        :rtype: RobotCtrlLimits
        """
        return RobotCtrlLimits(
            vx_limits=CoreLinearCtrlLimits(
                max_vel=self.robot.ctrl_vx_limits.max_vel,
                max_acc=self.robot.ctrl_vx_limits.max_acc,
                max_decel=self.robot.ctrl_vx_limits.max_decel,
                min_vel=self.robot.ctrl_vx_limits.min_vel,
            ),
            vy_limits=CoreLinearCtrlLimits(
                max_vel=self.robot.ctrl_vy_limits.max_vel,
                max_acc=self.robot.ctrl_vy_limits.max_acc,
                max_decel=self.robot.ctrl_vy_limits.max_decel,
                min_vel=self.robot.ctrl_vy_limits.min_vel,
            ),
            omega_limits=CoreAngularCtrlLimits(
                max_omega=self.robot.ctrl_omega_limits.max_omega,
                max_ang=self.robot.ctrl_omega_limits.max_ang,
                max_acc=self.robot.ctrl_omega_limits.max_acc,
                max_decel=self.robot.ctrl_omega_limits.max_decel,
                min_omega=self.robot.ctrl_omega_limits.min_omega,
            ),
        )

    @property
    def run_type(self) -> ComponentRunType:
        """
        Component run type: Timed, ActionServer or Event

        :return: Timed, ActionServer or Server
        :rtype: str
        """
        return self.config._run_type

    @run_type.setter
    def run_type(self, value: Union[ComponentRunType, str]):
        """Overrides property setter to restrict to implemented controller run types

        :param value: Run type
        :type value: Union[ComponentRunType, str]
        :raises ValueError: If run_type is unsupported
        """
        if value not in self.__allowed_run_types:
            raise ValueError(
                f"Component {self.node_name} cannot have run_type '{value}', can only run as one of the following: {self.__allowed_run_types}"
            )

        self.config._run_type = value

    @property
    def inputs_keys(self) -> List[TopicsKeys]:
        """
        Getter of component inputs key names that should be used in the inputs dictionary
        """
        return self._inputs_keys

    @property
    def outputs_keys(self) -> List[TopicsKeys]:
        """
        Getter of component outputs key names that should be used in the inputs dictionary
        """
        return self._outputs_keys

    # INPUTS/OUTPUTS AND CONFIGURATION
    def _ensure_not_launched(self, method_name: str) -> None:
        """Guards topic reconfiguration against running components.

        :param method_name: Name of the reconfiguration method, for the error
        :type method_name: str
        :raises RuntimeError: If the component has live ROS entities
        """
        launched = any(
            getattr(callback, "_subscriber", None) is not None
            for callback in self.callbacks.values()
        ) or any(
            getattr(publisher, "_publisher", None) is not None
            for publisher in self.publishers_dict.values()
        )
        if launched:
            raise RuntimeError(
                f"Cannot reconfigure '{method_name}' of component "
                f"'{self.node_name}' after launch. Configure topics before "
                "bringup, or restart the component."
            )

    def inputs(self, **kwargs):
        """
        Set component input streams (topics) : kwargs[topic_keyword]=Topic()
        """
        self._ensure_not_launched("inputs")
        if self.__allowed_inputs:
            kwargs["allowed_config"] = self.__allowed_inputs
        old_dict = (
            _parse_to_topics_dict(self._inputs_keys, self._inputs_list)
            if hasattr(self, "_inputs_list")
            else {}
        )
        topics_dict = update_topics(old_dict, **kwargs)
        (self._inputs_keys, _inputs) = _parse_from_topics_dict(topics_dict)
        # Update the list containing all the Topics (without None values)
        self._inputs_list = self._reparse_inputs_callbacks(_inputs)
        self.in_topics = [topic for topic in self._inputs_list if topic]
        # Rebuild the callbacks from the NEW topics
        self.callbacks = {
            in_topic.name: in_topic.msg_type.callback(
                in_topic, node_name=self.node_name
            )
            for in_topic in self.in_topics
        }

    def outputs(self, **kwargs):
        """
        Set component output streams (topics)
        """
        self._ensure_not_launched("outputs")
        if self.__allowed_outputs:
            kwargs["allowed_config"] = self.__allowed_outputs
        old_dict = (
            _parse_to_topics_dict(self._outputs_keys, self._outputs_list)
            if hasattr(self, "_outputs_list")
            else {}
        )
        topics_dict = update_topics(old_dict, **kwargs)
        (self._outputs_keys, _outputs) = _parse_from_topics_dict(topics_dict)
        self._outputs_list = self._reparse_outputs_converts(_outputs)
        self.out_topics = [topic for topic in self._outputs_list if topic]
        # Rebuild the publishers from the NEW topics
        self.publishers_dict = {
            out_topic.name: Publisher(out_topic, node_name=self.node_name)
            for out_topic in self.out_topics
        }

    def set_input(self, **kwargs) -> bool:
        """Set value of an input(s) topic

        :return: If input(s) successfully updated
        :rtype: bool
        """
        for key, value in kwargs.items():
            if TopicsKeys(key) in self._inputs_keys:
                # Update input value
                self.inputs(**{key: value})
            else:
                return False
        # All updated
        return True

    def set_output(self, **kwargs) -> bool:
        """Set value of an output(s) topic

        :return: If output is successfully updates
        :rtype: bool
        """
        for key, value in kwargs.items():
            if TopicsKeys(key) in self._outputs_keys:
                # Update input value
                self.outputs(**{key: value})
            else:
                return False
        # All updated
        return True

    def _update_inactive_input_topic(self, old_topic, new_topic):
        """Updates internal topics list with a new input topic.
        Overrides the parent hook to add child-specific list updates.
        """
        super()._update_inactive_input_topic(old_topic, new_topic)

        self.get_logger().info("Running child-specific topic update logic...")

        # Update self._inputs_list (KOMPASS-specific)
        try:
            idx = self._inputs_list.index(old_topic)
            self._inputs_list.pop(idx)
            self._inputs_list.insert(idx, new_topic)
        except ValueError:
            self.get_logger().debug(
                f"Old topic {old_topic.name} not in self._inputs_list."
            )

        # Re-parse inputs (KOMPASS-specific)
        self._inputs_list = self._reparse_inputs_callbacks(self._inputs_list)
        self.in_topics = [topic for topic in self._inputs_list if topic]

    def _update_inactive_output_topic(self, old_topic, new_topic):
        """Updates internal topics list with a new output topic.
        Overrides the parent hook to add child-specific list updates.
        """
        # (This updates self.out_topics and self.publishers_dict)
        super()._update_inactive_output_topic(old_topic, new_topic)

        self.get_logger().info("Running child-specific output topic update logic...")

        # Update self._outputs_list (KOMPASS-specific)
        try:
            idx = self._outputs_list.index(old_topic)
            self._outputs_list.pop(idx)
            self._outputs_list.insert(idx, new_topic)
        except ValueError:
            self.get_logger().debug(
                f"Old topic {old_topic.name} not in self._outputs_list."
            )

        if isinstance(new_topic, Topic):
            # Re-parse and rebuild if it was a Topic update (KOMPASS-specific)
            self._outputs_list = self._reparse_outputs_converts(self._outputs_list)
            self.out_topics = [topic for topic in self._outputs_list if topic]

    def __configure_input_from_file(
        self, idx: int, key: TopicsKeys, config_file: str
    ) -> None:
        """Configure component input topic from config file

        :param idx: Input index
        :type idx: int
        :param key: Input key name
        :type key: TopicsKeys
        :param config_file: Path to file
        :type config_file: str
        """
        topic_updated: bool = False
        topic_name = self.in_topic_name(key)
        # If the key does not correspond to a None value -> update topic
        if isinstance(topic_name, str):
            self._inputs_list[idx].from_file(
                config_file, f"{self.node_name}.inputs.{key}"
            )
        # TODO handle List case
        else:
            # Create a dummy topic to parse the value from file
            dummy_topic = Topic(name="dummy", msg_type="String")
            topic_updated = dummy_topic.from_file(
                config_file, f"{self.node_name}.inputs.{key}"
            )
            # If the key correspond to a None value -> create callback
            if topic_updated:
                self.in_topics.insert(
                    idx,
                    dummy_topic,
                )

    def __configure_output_from_file(
        self, idx: int, key: TopicsKeys, config_file: str
    ) -> None:
        """Configure component output topic from config file

        :param idx: Output index
        :type idx: int
        :param key: Output key name
        :type key: TopicsKeys
        :param config_file: Path to file
        :type config_file: str
        """
        topic_updated: bool = False
        topic_name = self.out_topic_name(key)
        if isinstance(topic_name, str):
            self._outputs_list[idx].from_file(
                config_file, f"{self.node_name}.outputs.{key}"
            )
        else:
            dummy_topic = Topic(name="dummy", msg_type="String")
            topic_updated: bool = dummy_topic.from_file(
                config_file, f"{self.node_name}.outputs.{key}"
            )
            if topic_updated:
                self.out_topics.insert(
                    idx,
                    dummy_topic,
                )

    def config_from_file(self, config_file: str):
        """
        Configure component from file

        :param config_file: Path to file (yaml, json, toml)
        :type config_file: str
        """
        super().config_from_file(config_file)
        # Set Inputs/Outputs
        for idx, key in enumerate(self._inputs_keys):
            self.__configure_input_from_file(idx, key, config_file)

        for idx, key in enumerate(self._outputs_keys):
            self.__configure_output_from_file(idx, key, config_file)

    @property
    def odom_tf_listener(self) -> Optional[TFListener]:
        """Gets a transform listener from the robot location frame to the world.

        The localization frame is not configured: it is read from the
        ``header.frame_id`` of the location messages, so this is None until the
        first one arrives. When the robot is already localized in the world
        frame the lookup resolves to the identity transform, so "no odometry"
        needs no special case.

        :return: TF listener from the location frame to the world frame
        :rtype: Optional[TFListener]
        """
        return self.input_tf_listener(
            TopicsKeys.ROBOT_LOCATION, self.config.frames.world
        )

    def transform_inputs_to(
        self, topic_key: TopicsKeys, goal_frame: str, static_tf: bool = False
    ) -> None:
        """Ask for every input under a key to be delivered in a given frame.

        Handles keys bound to several topics (such as multiple proximity
        sensors), each of which carries its own source frame in its messages.

        :param topic_key: Key of the component input topic(s)
        :type topic_key: TopicsKeys
        :param goal_frame: Frame the data should be expressed in
        :type goal_frame: str
        :param static_tf: Whether the sensors are rigidly mounted
        :type static_tf: bool
        """
        names = self.in_topic_name(topic_key)
        if not names:
            return
        for name in names if isinstance(names, list) else [names]:
            self.transform_input_to(name, goal_frame, static_tf=static_tf)

    def input_tf_listener(
        self,
        topic_key: TopicsKeys,
        goal_frame: str,
        static_tf: bool = False,
        idx: int = 0,
    ) -> Optional[TFListener]:
        """Gets a transform listener from an input's own frame to a given frame.

        The source frame is not configured anywhere: it is read from the
        ``header.frame_id`` of the data itself. This is the counterpart of
        ``transform_input_to``, for algorithms that need the transform (its
        translation and rotation) rather than transformed data.

        :param topic_key: Key of the component input topic
        :type topic_key: TopicsKeys
        :param goal_frame: Frame to transform into, usually one of ``config.frames``
        :type goal_frame: str
        :param static_tf: Whether the sensor is rigidly mounted
        :type static_tf: bool
        :param idx: Index of the input, for keys bound to several topics
        :type idx: int

        :return: TF listener, or None until the first message on that input
            arrives. Data already in the goal frame yields a listener that
            resolves to the identity transform.
        :rtype: Optional[TFListener]
        """
        callback = self.get_callback(topic_key, idx)
        if not callback or not callback.frame_id:
            return None
        return self.get_transform_listener(
            callback.frame_id, goal_frame, static_tf=static_tf
        )

    def resolve_input_tf(
        self,
        topic_key: TopicsKeys,
        goal_frame: Optional[str] = None,
        idx: int = 0,
    ) -> Tuple[bool, Optional[TransformStamped]]:
        """Resolve, at call time, the transform taking an input into a given frame.

        Unlike the transform cached on a callback (refreshed only on message
        arrival), this looks the TF up live, so a TF that came up late is still
        picked up. Pass the returned transform to the callback's ``get_output``
        to deliver the data in the goal frame.

        :param topic_key: Key of the component input topic
        :type topic_key: TopicsKeys
        :param goal_frame: Frame to deliver the data in, defaults to the
            configured world frame
        :type goal_frame: Optional[str]
        :param idx: Index of the input, for keys bound to several topics
        :type idx: int

        :return: Whether the input can be delivered in the goal frame, and the
            transform to ask for it with (None when none is needed)
        :rtype: Tuple[bool, Optional[TransformStamped]]
        """
        goal = goal_frame or self.config.frames.world
        callback = self.get_callback(topic_key, idx)
        # No frame to reason about: nothing to look up and nothing to transform,
        # so the data is taken as it arrived
        if not callback or not callback.frame_id:
            return True, None

        if callback.frame_id == goal:
            return True, None

        tf_listener = self.get_transform_listener(callback.frame_id, goal)
        if not tf_listener.got_transform:
            return False, None
        return True, tf_listener.transform

    def wait_input_tf(
        self,
        topic_key: TopicsKeys,
        idx: int = 0,
        timeout: Optional[float] = None,
        static_tf: bool = True,
    ) -> Optional[TFListener]:
        """Block until an input has delivered its first message and the
        transform from the input's own frame to the robot base is available.
        The first message is names the input's frame.

        :param topic_key: Key of the component input topic
        :type topic_key: TopicsKeys
        :param idx: Index of the input, for keys bound to several topics
        :type idx: int
        :type timeout: Optional[float]
        :param static_tf: Whether the input's frame is rigidly mounted
        :type static_tf: bool

        :return: The listener holding the transform, or None when the timeout
            passed
        :rtype: Optional[TFListener]
        """
        callback = self.get_callback(topic_key, idx)
        name = callback.input_topic.name if callback else str(topic_key)
        robot_base = self.config.frames.robot_base
        waited = 0.0
        tf_listener = None
        while self.context.ok() and (timeout is None or waited < timeout):
            tf_listener = self.input_tf_listener(
                topic_key, robot_base, static_tf=static_tf, idx=idx
            )
            if tf_listener is not None and tf_listener.got_transform:
                return tf_listener
            self.get_logger().info(
                f"Waiting for input '{name}' to deliver data and for its TF to "
                f"the robot base frame '{robot_base}'...",
                once=True,
            )
            time.sleep(self.config.topic_try_wait_timeout)
            waited += self.config.topic_try_wait_timeout
        missing = (
            "its first message"
            if tf_listener is None
            else f"its TF to the robot base frame '{robot_base}'"
        )
        if not self.context.ok():
            self.get_logger().warning(
                f"Input '{name}': stopped waiting for {missing}, the node is "
                "shutting down"
            )
            return None
        self.get_logger().warning(
            f"Input '{name}': {missing} is still not available after {timeout} seconds"
        )
        return None

    def wait_sensor_config(
        self, topic_key: TopicsKeys, idx: int = 0, timeout: Optional[float] = None
    ) -> Optional[SensorConfig]:
        """Describe a spatial sensor input (LaserScan or PointCloud2) as the
        core's ``SensorConfig``. Its mount pose from the transform of its own
        frame to the robot base and, for a point cloud, the encoding of its
        x/y/z fields read from the first message.

        :param topic_key: Key of the sensor input topic
        :type topic_key: TopicsKeys
        :param idx: Index of the input, for keys bound to several topics
        :type idx: int
        :param timeout: Seconds to wait before giving up, None waits
            indefinitely
        :type timeout: Optional[float]

        :return: The sensor description, or None when the timeout passed or
            the first message could not be decoded
        :rtype: Optional[SensorConfig]
        """
        tf_listener = self.wait_input_tf(topic_key, idx, timeout=timeout)
        if tf_listener is None:
            return None
        callback = self.get_callback(topic_key, idx)
        # Get a message out
        output = callback.get_output()
        if output is None:
            self.get_logger().warning(
                f"Sensor '{callback.input_topic.name}' delivered a message that "
                "could not be decoded (e.g. a point cloud without x/y/z fields)"
            )
            return None
        # Only point clouds carry a field encoding. Gets ignored for laser scan
        field_type = getattr(output, "x_field_datatype", None)
        return SensorConfig(
            position=tf_listener.translation,
            rotation=tf_listener.rotation,
            cloud_field_type=PointFieldType.from_int(field_type)
            if field_type is not None
            else PointFieldType.FLOAT32,
        )

    def in_topic_name(self, key: Union[str, TopicsKeys]) -> Union[str, List[str], None]:
        """Get the topic(s) name(s) corresponding to an input key name

        :param key: Input key name
        :type key: str
        :return: Topic(s) name(s)
        :rtype: Union[str, List[str], None]
        """
        key = key if isinstance(key, TopicsKeys) else TopicsKeys(key)
        if self._inputs_keys.count(key) > 1:
            names: List[str] = []
            for idx, k in enumerate(self._inputs_keys):
                if k == key:
                    if self._inputs_list[idx]:
                        names.append(self._inputs_list[idx].name)
            return names
        return (
            self._inputs_list[self._inputs_keys.index(key)].name
            if self._inputs_list[self._inputs_keys.index(key)]
            else None
        )

    def out_topic_name(
        self, key: Union[str, TopicsKeys]
    ) -> Union[str, List[str], None]:
        """Get the topic(s) name(s) corresponding to an output key name

        :param key: Output key name
        :type key: str
        :return: Topic(s) name(s)
        :rtype: Union[str, List[str], None]
        """
        key = key if isinstance(key, TopicsKeys) else TopicsKeys(key)
        if self._outputs_keys.count(key) > 1:
            names: List[str] = []
            for idx, k in enumerate(self._outputs_keys):
                if k == key:
                    if self._outputs_list[idx]:
                        names.append(self._outputs_list[idx].name)
            return names
        return (
            self._outputs_list[self._outputs_keys.index(key)].name
            if self._outputs_list[self._outputs_keys.index(key)]
            else None
        )

    def get_in_topic(
        self, key: Union[str, TopicsKeys]
    ) -> Union[Topic, List[Topic], None]:
        """Get the topic(s) corresponding to an input key name

        :param key: Input key name
        :type key: str
        :return: Topic(s)
        :rtype: Union[Topic, List[Topic], None]
        """
        key = key if isinstance(key, TopicsKeys) else TopicsKeys(key)
        if self._inputs_keys.count(key) > 1:
            topics: List[Topic] = []
            for idx, k in enumerate(self._inputs_keys):
                if k == key and self._inputs_list[idx]:
                    topics.append(self._inputs_list[idx])
            return topics
        return self._inputs_list[self._inputs_keys.index(key)]

    def get_out_topic(
        self, key: Union[str, TopicsKeys]
    ) -> Union[Topic, List[Topic], None]:
        """Get the topic(s) corresponding to an output key name

        :param key: Output key name
        :type key: str
        :return: Topic(s)
        :rtype: Union[Topic, List[Topic], None]
        """
        key = key if isinstance(key, TopicsKeys) else TopicsKeys(key)
        if self._outputs_keys.count(key) > 1:
            topics: List[Topic] = []
            for idx, k in enumerate(self._outputs_keys):
                if k == key and self._outputs_list[idx]:
                    topics.append(self._outputs_list[idx])
            return topics
        return self._outputs_list[self._outputs_keys.index(key)]

    def get_callback(
        self, key: Union[str, TopicsKeys], idx: int = 0
    ) -> Optional[GenericCallback]:
        """Get callback with given input key name

        :param key: Input key name
        :type key: str
        :param idx: Index of the input of multiple inputs correspond to the same key, defaults to 0
        :type idx: int, optional
        :raises KeyError: If key is not found in component inputs
        :return: Callback object
        :rtype: GenericCallback
        """
        try:
            topic_names: Union[str, List[str], None] = self.in_topic_name(key)
        except ValueError as e:
            raise KeyError(
                f"Unknown input key '{key}' for component '{self.node_name}'"
            ) from e
        if isinstance(topic_names, List):
            if idx >= len(topic_names):
                raise KeyError(
                    f"Input '{key}' of component '{self.node_name}' has "
                    f"{len(topic_names)} topics; index {idx} is out of range"
                )
            topic_name = topic_names[idx]
        else:
            topic_name = topic_names
        if topic_name is None:
            return None
        try:
            return self.callbacks[topic_name]
        except KeyError as e:
            raise KeyError(
                f"Input '{key}' of component '{self.node_name}' maps to topic "
                f"'{topic_name}' but no callback exists for it (callbacks: "
                f"{list(self.callbacks)}) - the input topics and callbacks "
                "are out of sync"
            ) from e

    def get_publisher(self, key: Union[str, TopicsKeys], idx: int = 0) -> Publisher:
        """Get publisher with given output key name

        :param key: Output topic key name
        :type key: str
        :param idx: Index of the output of multiple inputs correspond to the same key, defaults to 0
        :type idx: int, optional
        :raises KeyError: If key is not found in component outputs
        :return: Publisher object
        :rtype: Publisher
        """
        try:
            topic_names: Union[str, List[str], None] = self.out_topic_name(key)
        except ValueError as e:
            raise KeyError(
                f"Unknown output key '{key}' for component '{self.node_name}'"
            ) from e
        if isinstance(topic_names, List):
            if idx >= len(topic_names):
                raise KeyError(
                    f"Output '{key}' of component '{self.node_name}' has "
                    f"{len(topic_names)} topics; index {idx} is out of range"
                )
            topic_name = topic_names[idx]
        else:
            topic_name = topic_names
        if topic_name is None:
            raise KeyError(
                f"Output '{key}' of component '{self.node_name}' has no topic set"
            )
        try:
            return self.publishers_dict[topic_name]
        except KeyError as e:
            raise KeyError(
                f"Output '{key}' of component '{self.node_name}' maps to topic "
                f"'{topic_name}' but no publisher exists for it (publishers: "
                f"{list(self.publishers_dict)}) - the output topics and "
                "publishers are out of sync"
            ) from e

    def callbacks_inputs_check(
        self,
        inputs_to_check: Optional[List[str]] = None,
        inputs_to_exclude: Optional[List[str]] = None,
    ) -> bool:
        """
        Check that all node inputs are provided before executing callback
        """
        input_wait_time: float = 0.0
        while not self.got_all_inputs(inputs_to_check, inputs_to_exclude):
            unavailable_topics = self.get_missing_inputs()
            self.get_logger().warning(
                f"{self.node_name} inputs: '{unavailable_topics}' are not available. Waiting for maximum of {self.config.topic_subscription_timeout}seconds...",
                once=True,
            )
            self.health_status.set_fail_system(topic_names=unavailable_topics)
            input_wait_time += 1 / self.config.loop_rate
            time.sleep(1 / self.config.loop_rate)

            if input_wait_time >= self.config.topic_subscription_timeout:
                self.get_logger().error(
                    f"{self.node_name} inputs: '{unavailable_topics}' are not available. ABORTING"
                )
                return False
            # Inputs are all available -> execute function
        return True

    @property
    def _inputs_json(self) -> Union[str, bytes, bytearray]:
        """
        Override Serialize component inputs to json to handle None values

        :return: Serialized inputs
        :rtype:  str | bytes | bytearray
        """
        if not hasattr(self, "in_topics"):
            return "[]"
        return json.dumps([
            (topic_key.value, topic.to_json()) if topic else (topic_key.value, None)
            for topic_key, topic in zip(self._inputs_keys, self._inputs_list)
        ])

    @_inputs_json.setter
    def _inputs_json(self, value: Union[str, bytes, bytearray]):
        """
        Component inputs from serialized inputs (json)

        :return: Serialized inputs
        :rtype:  str | bytes | bytearray

        :param value: Serialized inputs
        :type value: Union[str, bytes, bytearray]
        """
        topics_and_keys = json.loads(value)
        self._inputs_keys = [TopicsKeys(pair[0]) for pair in topics_and_keys]
        inputs = [
            Topic(**json.loads(pair[1])) if pair[1] else None
            for pair in topics_and_keys
        ]
        self._inputs_list = self._reparse_inputs_callbacks(inputs)
        self.in_topics = [topic for topic in self._inputs_list if topic]
        self.callbacks = {
            input.name: input.msg_type.callback(input, node_name=self.node_name)
            for input in self.in_topics
        }

    @property
    def _outputs_json(self) -> Union[str, bytes, bytearray]:
        """
        Serialize component inputs to json

        :return: Serialized inputs
        :rtype:  str | bytes | bytearray
        """
        if not hasattr(self, "out_topics"):
            return "[]"
        return json.dumps([
            (topic_key.value, topic.to_json()) if topic else (topic_key.value, None)
            for topic_key, topic in zip(self._outputs_keys, self._outputs_list)
        ])

    @_outputs_json.setter
    def _outputs_json(self, value: Union[str, bytes, bytearray]):
        """
        Component inputs from serialized inputs (json)

        :return: Serialized inputs
        :rtype:  str | bytes | bytearray

        :param value: Serialized inputs
        :type value: Union[str, bytes, bytearray]
        """
        topics_and_keys = json.loads(value)
        self._outputs_keys = [TopicsKeys(pair[0]) for pair in topics_and_keys]
        outputs = [
            Topic(**json.loads(pair[1])) if pair[1] else None
            for pair in topics_and_keys
        ]
        self._outputs_list = self._reparse_outputs_converts(outputs)
        self.out_topics = [topic for topic in self._outputs_list if topic]
        self.publishers_dict = {
            output.name: Publisher(output, node_name=self.node_name)
            for output in self.out_topics
        }
