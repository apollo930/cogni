import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from serial import Serial, SerialException
from std_msgs.msg import Bool, Float32


class ObjectFollowNode(Node):
	def __init__(self) -> None:
		super().__init__("object_follow")
		self.declare_parameter("serial_port", "/dev/propeller")
		self.declare_parameter("baud_rate", 115200)
		self.declare_parameter("offset_topic", "object_offset")
		self.declare_parameter("found_topic", "object_found")
		self.declare_parameter("reached_topic", "reached")
		self.declare_parameter("offset_tolerance", 0.05)
		self.declare_parameter("control_period_sec", 0.45)
		self.declare_parameter("forward_command", "w")
		self.declare_parameter("pid_kp", 0.12)
		self.declare_parameter("pid_ki", 0.0)
		self.declare_parameter("pid_kd", 0.00)
		self.declare_parameter("pid_integral_limit", 1.0)
		self.declare_parameter("min_turn_scale", 0.5)
		self.declare_parameter("max_turn_scale", 0.9)

		self.serial_port = self.get_parameter("serial_port").get_parameter_value().string_value
		self.baud_rate = int(self.get_parameter("baud_rate").get_parameter_value().integer_value)
		self.offset_topic = self.get_parameter("offset_topic").get_parameter_value().string_value
		self.found_topic = self.get_parameter("found_topic").get_parameter_value().string_value
		self.reached_topic = self.get_parameter("reached_topic").get_parameter_value().string_value
		self.offset_tolerance = float(
			self.get_parameter("offset_tolerance").get_parameter_value().double_value
		)
		self.control_period_sec = float(
			self.get_parameter("control_period_sec").get_parameter_value().double_value
		)
		self.forward_command = self.get_parameter("forward_command").get_parameter_value().string_value
		self.pid_kp = float(self.get_parameter("pid_kp").get_parameter_value().double_value)
		self.pid_ki = float(self.get_parameter("pid_ki").get_parameter_value().double_value)
		self.pid_kd = float(self.get_parameter("pid_kd").get_parameter_value().double_value)
		self.pid_integral_limit = float(
			self.get_parameter("pid_integral_limit").get_parameter_value().double_value
		)
		self.min_turn_scale = float(
			self.get_parameter("min_turn_scale").get_parameter_value().double_value
		)
		self.max_turn_scale = float(
			self.get_parameter("max_turn_scale").get_parameter_value().double_value
		)

		if self.offset_tolerance <= 0.0:
			self.get_logger().warn("offset_tolerance must be > 0. Falling back to 0.05.")
			self.offset_tolerance = 0.05

		if self.control_period_sec <= 0.0:
			self.get_logger().warn("control_period_sec must be > 0. Falling back to 0.1.")
			self.control_period_sec = 0.1

		self.forward_command = (self.forward_command or "w").strip() or "w"
		self.forward_command = self.forward_command[0]
		self.min_turn_scale = min(max(self.min_turn_scale, 0.5), 0.9)
		self.max_turn_scale = min(max(self.max_turn_scale, 0.5), 0.9)
		if self.max_turn_scale < self.min_turn_scale:
			self.get_logger().warn(
				"max_turn_scale is smaller than min_turn_scale. Swapping values."
			)
			self.min_turn_scale, self.max_turn_scale = (
				self.max_turn_scale,
				self.min_turn_scale,
			)

		try:
			self.serial_conn = Serial(self.serial_port, self.baud_rate, timeout=0)
		except SerialException as exc:
			self.get_logger().error(
				f"Failed to open serial port '{self.serial_port}' at {self.baud_rate} baud: {exc}"
			)
			raise RuntimeError("Serial open failed") from exc

		self.latest_offset: Optional[float] = None
		self.control_active = False
		self.locked_on_target = False
		self.last_idle_log_time = 0.0
		self.last_wait_handoff_log_time = 0.0
		self.pid_integral = 0.0
		self.pid_prev_error: Optional[float] = None
		self.pid_prev_time: Optional[float] = None

		found_qos = QoSProfile(depth=1)
		found_qos.history = QoSHistoryPolicy.KEEP_LAST
		found_qos.reliability = QoSReliabilityPolicy.RELIABLE
		found_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL

		self.create_subscription(Bool, self.found_topic, self._found_cb, found_qos)
		self.create_subscription(Float32, self.offset_topic, self._offset_cb, 10)
		self.create_subscription(Bool, self.reached_topic, self._reached_cb, 10)
		self.timer = self.create_timer(self.control_period_sec, self._control_loop)

		self.get_logger().info(
			f"Started object_follow. Waiting for found=True on '{self.found_topic}', then controlling from "
			f"'{self.offset_topic}' and writing to {self.serial_port}. "
			f"offset_tolerance={self.offset_tolerance:.3f}."
		)

	def _found_cb(self, msg: Bool) -> None:
		if msg.data:
			if not self.control_active:
				self.get_logger().info("Received found=True. Taking over follow control.")
			self.control_active = True
			self.locked_on_target = True
			return

		if self.locked_on_target:
			# Keep following after lock-on; ignore transient found=False updates.
			return

		if self.control_active:
			self.get_logger().info("Received found=False. Releasing follow control.")
		self.control_active = False
		self._reset_pid_state()

	def _reached_cb(self, msg: Bool) -> None:
		if msg.data:
			self.get_logger().info("Received reached=True. Shutting down obj_follow.")
			self.destroy_node()
			if rclpy.ok():
				rclpy.shutdown()

	def _offset_cb(self, msg: Float32) -> None:
		self.latest_offset = float(msg.data)

	def _control_loop(self) -> None:
		if not self.control_active:
			self._reset_pid_state()
			now = time.monotonic()
			if now - self.last_wait_handoff_log_time >= 1.0:
				self.last_wait_handoff_log_time = now
				self.get_logger().info(
					f"Waiting for found=True on topic '{self.found_topic}'..."
				)
			return

		if self.latest_offset is None:
			self._reset_pid_state()
			now = time.monotonic()
			if now - self.last_idle_log_time >= 1.0:
				self.last_idle_log_time = now
				self.get_logger().info("Waiting for object_offset messages...")
			return

		offset = self.latest_offset
		if abs(offset) > self.offset_tolerance:
			error = -offset
			pid_output = self._compute_pid_output(error)
			# Direction is determined by image geometry; PID controls only magnitude.
			turn_left = offset < 0.0
			turn_scale = min(max(abs(pid_output), self.min_turn_scale), self.max_turn_scale)
			turn_command = self._encode_turn_command(turn_left=turn_left, scale=turn_scale)
			self._send_serial(turn_command)
			self._send_serial(self.forward_command)
		else:
			self._reset_pid_state()
			self._send_serial(self.forward_command)

	def _compute_pid_output(self, error: float) -> float:
		now = time.monotonic()
		if self.pid_prev_time is None:
			dt = self.control_period_sec
		else:
			dt = max(now - self.pid_prev_time, 1e-3)

		self.pid_integral += error * dt
		self.pid_integral = min(
			max(self.pid_integral, -self.pid_integral_limit),
			self.pid_integral_limit,
		)

		if self.pid_prev_error is None:
			derivative = 0.0
		else:
			derivative = (error - self.pid_prev_error) / dt

		self.pid_prev_error = error
		self.pid_prev_time = now

		return (
			self.pid_kp * error
			+ self.pid_ki * self.pid_integral
			+ self.pid_kd * derivative
		)

	def _reset_pid_state(self) -> None:
		self.pid_integral = 0.0
		self.pid_prev_error = None
		self.pid_prev_time = None

	def _encode_turn_command(self, turn_left: bool, scale: float) -> str:
		available_scales = [0.5, 0.6, 0.7, 0.8, 0.9]
		nearest_scale = min(available_scales, key=lambda s: abs(s - scale))
		if turn_left:
			left_map = {0.9: "1", 0.8: "2", 0.7: "3", 0.6: "4", 0.5: "5"}
			return left_map[nearest_scale]
		right_map = {0.5: "6", 0.6: "7", 0.7: "8", 0.8: "9", 0.9: "0"}
		return right_map[nearest_scale]

	def _send_serial(self, command: str) -> None:
		formatted_command = f"{command}\n"
		try:
			self.serial_conn.write(formatted_command.encode("ascii"))
			self.serial_conn.flush()
		except (UnicodeEncodeError, SerialException) as exc:
			self.get_logger().error(f"Serial write failed for command '{formatted_command}': {exc}")

	def destroy_node(self) -> None:
		if hasattr(self, "serial_conn") and self.serial_conn is not None:
			self.serial_conn.close()
		super().destroy_node()


def main(args=None) -> None:
	rclpy.init(args=args)
	node = None
	try:
		node = ObjectFollowNode()
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		if node is not None:
			node.destroy_node()
		if rclpy.ok():
			rclpy.shutdown()


if __name__ == "__main__":
	main()
