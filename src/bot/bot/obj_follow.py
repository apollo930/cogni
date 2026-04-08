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
		self.declare_parameter("offset_tolerance", 0.05)
		self.declare_parameter("control_period_sec", 0.1)
		self.declare_parameter("right_command", "d")
		self.declare_parameter("left_command", "a")
		self.declare_parameter("forward_command", "w")
		self.declare_parameter("stop_keyword", "reached")

		self.serial_port = self.get_parameter("serial_port").get_parameter_value().string_value
		self.baud_rate = int(self.get_parameter("baud_rate").get_parameter_value().integer_value)
		self.offset_topic = self.get_parameter("offset_topic").get_parameter_value().string_value
		self.found_topic = self.get_parameter("found_topic").get_parameter_value().string_value
		self.offset_tolerance = float(
			self.get_parameter("offset_tolerance").get_parameter_value().double_value
		)
		self.control_period_sec = float(
			self.get_parameter("control_period_sec").get_parameter_value().double_value
		)
		self.right_command = self.get_parameter("right_command").get_parameter_value().string_value
		self.left_command = self.get_parameter("left_command").get_parameter_value().string_value
		self.forward_command = self.get_parameter("forward_command").get_parameter_value().string_value
		self.stop_keyword = (
			self.get_parameter("stop_keyword").get_parameter_value().string_value.strip().lower()
		)

		if self.offset_tolerance <= 0.0:
			self.get_logger().warn("offset_tolerance must be > 0. Falling back to 0.05.")
			self.offset_tolerance = 0.05

		if self.control_period_sec <= 0.0:
			self.get_logger().warn("control_period_sec must be > 0. Falling back to 0.1.")
			self.control_period_sec = 0.1

		self.right_command = (self.right_command or "d").strip() or "d"
		self.left_command = (self.left_command or "a").strip() or "a"
		self.forward_command = (self.forward_command or "w").strip() or "w"
		self.stop_keyword = self.stop_keyword or "reached"

		try:
			self.serial_conn = Serial(self.serial_port, self.baud_rate, timeout=0)
		except SerialException as exc:
			self.get_logger().error(
				f"Failed to open serial port '{self.serial_port}' at {self.baud_rate} baud: {exc}"
			)
			raise RuntimeError("Serial open failed") from exc

		self.latest_offset: Optional[float] = None
		self.control_active = False
		self.stopped_by_reached = False
		self.serial_text_buffer = ""
		self.last_idle_log_time = 0.0
		self.last_wait_handoff_log_time = 0.0

		found_qos = QoSProfile(depth=1)
		found_qos.history = QoSHistoryPolicy.KEEP_LAST
		found_qos.reliability = QoSReliabilityPolicy.RELIABLE
		found_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL

		self.create_subscription(Bool, self.found_topic, self._found_cb, found_qos)
		self.create_subscription(Float32, self.offset_topic, self._offset_cb, 10)
		self.timer = self.create_timer(self.control_period_sec, self._control_loop)

		self.get_logger().info(
			f"Started object_follow. Waiting for found=True on '{self.found_topic}', then controlling from "
			f"'{self.offset_topic}' and writing to {self.serial_port}. "
			f"offset_tolerance={self.offset_tolerance:.3f}, stop_keyword='{self.stop_keyword}'."
		)

	def _found_cb(self, msg: Bool) -> None:
		if self.stopped_by_reached:
			return

		if msg.data:
			if not self.control_active:
				self.get_logger().info("Received found=True. Taking over follow control.")
			self.control_active = True
			return

		if self.control_active:
			self.get_logger().info("Received found=False. Releasing follow control.")
		self.control_active = False

	def _offset_cb(self, msg: Float32) -> None:
		self.latest_offset = float(msg.data)

	def _control_loop(self) -> None:
		self._poll_serial_feedback()
		if self.stopped_by_reached:
			return

		if not self.control_active:
			now = time.monotonic()
			if now - self.last_wait_handoff_log_time >= 1.0:
				self.last_wait_handoff_log_time = now
				self.get_logger().info(
					f"Waiting for found=True on topic '{self.found_topic}'..."
				)
			return

		if self.latest_offset is None:
			now = time.monotonic()
			if now - self.last_idle_log_time >= 1.0:
				self.last_idle_log_time = now
				self.get_logger().info("Waiting for object_offset messages...")
			return

		offset = self.latest_offset
		if offset > self.offset_tolerance:
			self._send_serial(self.right_command)
			self._send_serial(self.forward_command)
		elif offset < -self.offset_tolerance:
			self._send_serial(self.left_command)
		else:
			self._send_serial(self.forward_command)

	def _poll_serial_feedback(self) -> None:
		try:
			waiting = self.serial_conn.in_waiting
			if waiting <= 0:
				return
			data = self.serial_conn.read(waiting)
		except SerialException as exc:
			self.get_logger().error(f"Serial read failed: {exc}")
			return

		if not data:
			return

		text = data.decode("utf-8", errors="ignore")
		if not text:
			return

		self.serial_text_buffer = (self.serial_text_buffer + text.lower())[-512:]
		if self.stop_keyword in self.serial_text_buffer:
			self.control_active = False
			self.stopped_by_reached = True
			self.timer.cancel()
			self.get_logger().info(
				f"Received '{self.stop_keyword}' from serial. Stopping object follow."
			)

	def _send_serial(self, command: str) -> None:
		try:
			self.serial_conn.write(command.encode("ascii"))
			self.serial_conn.flush()
		except (UnicodeEncodeError, SerialException) as exc:
			self.get_logger().error(f"Serial write failed for command '{command}': {exc}")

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
