import glob
from dataclasses import dataclass, field
from typing import List, Sequence, Tuple, TypeVar, Any

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


@dataclass
class ArmConfig:
    name: str
    topic: str
    joint_ids: List[int]
    num_robot_joints: int
    joint_signs: List[int]
    best_offsets: List[float]
    gripper_enabled: bool
    gripper_range_rad: Tuple[float, float]
    joint_names: List[str] = field(init=False)

    def __post_init__(self) -> None:
        self.joint_names = [f"joint_{idx + 1}" for idx in range(self.num_robot_joints)]
        if self.gripper_enabled:
            self.joint_names.append("gripper_joint")

    @property
    def actuator_count(self) -> int:
        return self.num_robot_joints + (1 if self.gripper_enabled else 0)

    def validate(self, logger) -> None:
        if len(self.joint_signs) != self.num_robot_joints:
            logger.warn(
                f"{self.name} joint_signs length ({len(self.joint_signs)}) "
                f"differs from num_robot_joints ({self.num_robot_joints})."
            )
        if len(self.best_offsets) != self.num_robot_joints:
            logger.warn(
                f"{self.name} best_offsets length ({len(self.best_offsets)}) "
                f"differs from num_robot_joints ({self.num_robot_joints})."
            )
        if len(self.joint_ids) != self.actuator_count:
            logger.warn(
                f"{self.name} joint_ids length ({len(self.joint_ids)}) "
                f"differs from expected actuator_count ({self.actuator_count})."
            )
        if len(self.gripper_range_rad) != 2:
            logger.warn(f"{self.name} gripper_range_rad must contain exactly two values.")


T = TypeVar("T")


class DualArmGelloPublisher(Node):
    def __init__(self):
        super().__init__(
            "gello_publisher",
            allow_undeclared_parameters=True,
            automatically_declare_parameters_from_overrides=True,
        )

        # 不再手动声明参数，因为已经通过 automatically_declare_parameters_from_overrides 自动声明了
        # 直接获取参数值或使用默认值
        if self.has_parameter("com_port"):
            self.com_port = str(self.get_parameter("com_port").value)
        else:
            self.com_port = self.determine_default_com_port()
            
        if self.has_parameter("publish_rate_hz"):
            self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        else:
            self.publish_rate_hz = 500.0
            
        if self.publish_rate_hz <= 0.0:
            self.get_logger().warn("publish_rate_hz must be > 0. Falling back to 500 Hz.")
            self.publish_rate_hz = 500.0

        self.left_arm = self._load_arm_config("left")
        self.right_arm = self._load_arm_config("right")
        self.left_arm.validate(self.get_logger())
        self.right_arm.validate(self.get_logger())

        combined_joint_ids = self.left_arm.joint_ids + self.right_arm.joint_ids
        self.initialize_gello_driver(combined_joint_ids)

        self.left_publisher = self.create_publisher(JointState, self.left_arm.topic, 10)
        self.right_publisher = self.create_publisher(JointState, self.right_arm.topic, 10)

        timer_period = 1.0 / self.publish_rate_hz
        self.timer = self.create_timer(timer_period, self.publish_joint_states)

    def determine_default_com_port(self) -> str:
        matches = glob.glob("/dev/gello*")
        if matches:
            self.get_logger().info(f"Auto-detected com_ports: {matches}")
            return matches[0]
        self.get_logger().warn("No com_ports detected. Please specify the com_port manually.")
        return "INVALID_COM_PORT"

    def initialize_gello_driver(self, joint_ids: Sequence[int]) -> None:
        from gello_device.gello.dynamixel.driver import DynamixelDriver

        self.driver = DynamixelDriver(list(joint_ids), port=self.com_port, baudrate=57600)

    def _get_param_value(self, name: str, default: T) -> T:
        if self.has_parameter(name):
            return self.get_parameter(name).value  # type: ignore[return-value]
        return default

    def _load_arm_config(self, prefix: str) -> ArmConfig:
        default_topic = f"/{prefix}/gello/joint_states"

        topic = str(self._get_param_value(f"{prefix}_topic", default_topic))
        num_joints = int(self._get_param_value(f"{prefix}_num_joints", 7))
        joint_ids = [int(j) for j in self._get_param_value(f"{prefix}_joint_ids", [])]
        joint_signs = [int(sign) for sign in self._get_param_value(f"{prefix}_joint_signs", [1] * num_joints)]
        best_offsets = [
            float(offset) for offset in self._get_param_value(f"{prefix}_best_offsets", [0.0] * num_joints)
        ]
        gripper = bool(self._get_param_value(f"{prefix}_gripper", True))
        gripper_range_values = self._get_param_value(f"{prefix}_gripper_range_rad", [0.0, 1.0])
        gripper_range = tuple(float(val) for val in gripper_range_values)

        return ArmConfig(
            name=prefix,
            topic=topic,
            joint_ids=joint_ids,
            num_robot_joints=num_joints,
            joint_signs=joint_signs,
            best_offsets=best_offsets,
            gripper_enabled=gripper,
            gripper_range_rad=gripper_range,
        )

    def publish_joint_states(self) -> None:
        joint_values = list(self.driver.get_joints())
        expected_total = self.left_arm.actuator_count + self.right_arm.actuator_count

        if len(joint_values) < expected_total:
            self.get_logger().error(
                f"Driver returned {len(joint_values)} joints, "
                f"but {expected_total} were expected."
            )
            return

        left_slice = joint_values[: self.left_arm.actuator_count]
        right_slice = joint_values[self.left_arm.actuator_count : expected_total]

        left_msg = self._build_joint_state(self.left_arm, left_slice)
        right_msg = self._build_joint_state(self.right_arm, right_slice)

        self.left_publisher.publish(left_msg)
        self.right_publisher.publish(right_msg)

    def _build_joint_state(self, arm: ArmConfig, actuator_values: Sequence[float]) -> JointState:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = arm.joint_names

        corrected_positions: List[float] = []
        for idx in range(arm.num_robot_joints):
            raw_value = float(actuator_values[idx])
            corrected_value = (raw_value - arm.best_offsets[idx]) * arm.joint_signs[idx]
            corrected_positions.append(corrected_value)
        msg.position = corrected_positions

        if arm.gripper_enabled:
            gripper_value = float(actuator_values[-1])
            msg.position.append(self._gripper_readout_to_percent(gripper_value, arm.gripper_range_rad))

        return msg

    @staticmethod
    def _gripper_readout_to_percent(gripper_position: float, gripper_range: Tuple[float, float]) -> float:
        low, high = gripper_range
        if high == low:
            return 0.0
        gripper_percent = (gripper_position - low) / (high - low)
        return max(0.0, min(1.0, gripper_percent))


def main(args=None):
    rclpy.init(args=args)
    gello_publisher = DualArmGelloPublisher()
    rclpy.spin(gello_publisher)
    gello_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()