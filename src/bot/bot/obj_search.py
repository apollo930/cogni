import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from serial import Serial, SerialException
from std_msgs.msg import Bool, Float32, String


class ObjectSearchNode(Node):
	def __init__(self) -> None:
		super().__init__("object_search")
		self.declare_parameter("serial_port", "/dev/propeller")
		self.declare_parameter("baud_rate", 115200)
		self.declare_parameter("search_command", "d")
		self.declare_parameter("send_period_sec", 0.5)
		self.declare_parameter("detection_topic", "object_offset")
		self.declare_parameter("target_topic", "obj")
		self.declare_parameter("found_topic", "object_found")
		self.declare_parameter("reached_topic", "reached")

		self.serial_port = self.get_parameter("serial_port").get_parameter_value().string_value
		self.baud_rate = int(self.get_parameter("baud_rate").get_parameter_value().integer_value)
		self.search_command = (
			self.get_parameter("search_command").get_parameter_value().string_value.strip()
		)
		self.send_period_sec = float(
			self.get_parameter("send_period_sec").get_parameter_value().double_value
		)
		self.detection_topic = (
			self.get_parameter("detection_topic").get_parameter_value().string_value
		)
		self.target_topic = (
			self.get_parameter("target_topic").get_parameter_value().string_value
		)
		self.found_topic = (
			self.get_parameter("found_topic").get_parameter_value().string_value
		)
		self.reached_topic = (
			self.get_parameter("reached_topic").get_parameter_value().string_value
		)

		if not self.search_command:
			self.get_logger().warn("search_command is empty. Falling back to 'd'.")
			self.search_command = "0"
		self.search_command = self.search_command[0]

		if self.send_period_sec <= 0.0:
			self.get_logger().warn("send_period_sec must be > 0. Falling back to 0.2.")
			self.send_period_sec = 0.2

		try:
			self.serial_conn = Serial(self.serial_port, self.baud_rate, timeout=0)
		except SerialException as exc:
			self.get_logger().error(
				f"Failed to open serial port '{self.serial_port}' at {self.baud_rate} baud: {exc}"
			)
			raise RuntimeError("Serial open failed") from exc

		self.object_seen = False
		self.search_enabled = False
		self.current_target = ""
		self.last_log_time = 0.0
		self.found_state = False

		found_qos = QoSProfile(depth=1)
		found_qos.history = QoSHistoryPolicy.KEEP_LAST
		found_qos.reliability = QoSReliabilityPolicy.RELIABLE
		found_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
		self.found_pub = self.create_publisher(Bool, self.found_topic, found_qos)

		target_qos = QoSProfile(depth=1)
		target_qos.history = QoSHistoryPolicy.KEEP_LAST
		target_qos.reliability = QoSReliabilityPolicy.RELIABLE
		target_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL

		self.create_subscription(String, self.target_topic, self._target_cb, target_qos)
		self.create_subscription(Float32, self.detection_topic, self._seen_cb, 10)
		self.create_subscription(Bool, self.reached_topic, self._reached_cb, 10)
		self.timer = self.create_timer(self.send_period_sec, self._send_search_command)
		self._publish_found(False)

		self.get_logger().info(
			f"Started object_search. Waiting for target on topic '{self.target_topic}'. "
			f"After target command, sends '{self.search_command}' to {self.serial_port} "
			f"every {self.send_period_sec:.2f}s until topic '{self.detection_topic}' receives data."
		)

	def _target_cb(self, msg: String) -> None:
		target = msg.data.strip().lower()
		if not target:
			self.get_logger().warn("Received empty target command on obj; ignoring.")
			return

		if self.object_seen and target == self.current_target:
			self.get_logger().info(
				f"Received same target '{target}' after detection; keeping found state latched."
			)
			return

		self.current_target = target
		self.object_seen = False
		self.search_enabled = True
		self.last_log_time = 0.0
		self._publish_found(False)
		self.get_logger().info(
			f"Received target '{self.current_target}' on topic '{self.target_topic}'. Starting search loop."
		)

	def _seen_cb(self, msg: Float32) -> None:
		if not self.search_enabled or self.object_seen:
			return

		self.object_seen = True
		self.search_enabled = False
		self._publish_found(True)
		self.get_logger().info(
			f"Object detected (offset={msg.data:.3f}). Stopping search command loop."
		)

	def _publish_found(self, is_found: bool) -> None:
		if self.found_state == is_found:
			return

		self.found_state = is_found
		self.found_pub.publish(Bool(data=is_found))
		self.get_logger().info(
			f"Published found={is_found} on topic '{self.found_topic}'."
		)

	def _reached_cb(self, msg: Bool) -> None:
		if msg.data:
			self.get_logger().info("Received reached=True. Shutting down obj_search.")
			self.destroy_node()
			if rclpy.ok():
				rclpy.shutdown()

	def _send_search_command(self) -> None:
		if not self.search_enabled or self.object_seen:
			return

		try:
			self.serial_conn.write(f"{self.search_command}\n".encode("ascii"))
			self.serial_conn.flush()
		except (UnicodeEncodeError, SerialException) as exc:
			self.get_logger().error(f"Serial write failed: {exc}")
			return

		now = time.monotonic()
		if now - self.last_log_time >= 1.0:
			self.last_log_time = now
			self.get_logger().info(
				f"Searching for '{self.current_target}'... sent '{self.search_command}' to {self.serial_port}"
			)

	def destroy_node(self) -> None:
		if hasattr(self, "serial_conn") and self.serial_conn is not None:
			self.serial_conn.close()
		super().destroy_node()


def main(args=None) -> None:
	rclpy.init(args=args)
	node = None
	try:
		node = ObjectSearchNode()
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
