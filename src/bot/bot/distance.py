import re
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from serial import Serial, SerialException
from std_msgs.msg import Bool, Float32


class DistanceReachedNode(Node):
	def __init__(self) -> None:
		super().__init__("distance_reached")
		self.declare_parameter("serial_port", "/dev/arduino-mega")
		self.declare_parameter("baud_rate", 115200)
		self.declare_parameter("distance_threshold_cm", 25.0)
		self.declare_parameter("offset_topic", "object_offset")
		self.declare_parameter("reached_topic", "reached")
		self.declare_parameter("offset_tolerance", 0.05)

		self.serial_port = self.get_parameter("serial_port").get_parameter_value().string_value
		self.baud_rate = int(self.get_parameter("baud_rate").get_parameter_value().integer_value)
		self.distance_threshold_cm = float(
			self.get_parameter("distance_threshold_cm").get_parameter_value().double_value
		)
		self.offset_topic = self.get_parameter("offset_topic").get_parameter_value().string_value
		self.reached_topic = self.get_parameter("reached_topic").get_parameter_value().string_value
		self.offset_tolerance = float(
			self.get_parameter("offset_tolerance").get_parameter_value().double_value
		)
		self.poll_period_sec = 0.05
		self.publish_period_sec = 0.1
		self.publish_duration_sec = 10.0

		self.latest_offset: Optional[float] = None
		self.latest_distance_cm: Optional[float] = None
		self.distance_gate_open = False
		self.publish_started = False
		self.publish_start_time: Optional[float] = None

		self._rx_buffer = ""
		self._distance_pattern = re.compile(r"[-+]?\d*\.?\d+")

		try:
			self.serial_conn = Serial(self.serial_port, self.baud_rate, timeout=0)
		except SerialException as exc:
			self.get_logger().error(
				f"Failed to open serial port '{self.serial_port}' at {self.baud_rate} baud: {exc}"
			)
			raise RuntimeError("Serial open failed") from exc

		self.found_pub = self.create_publisher(Bool, self.reached_topic, 10)
		self.create_subscription(Float32, self.offset_topic, self._offset_cb, 10)

		self.poll_timer = self.create_timer(self.poll_period_sec, self._poll_loop)
		self.publish_timer = None

		self.get_logger().info(
			f"Started distance_reached. Reading distance from {self.serial_port}. "
			f"Will arm when distance < {self.distance_threshold_cm:.2f} cm, then publish "
			f"reached=True on '{self.reached_topic}' once |offset| < {self.offset_tolerance:.3f}."
		)

	def _offset_cb(self, msg: Float32) -> None:
		self.latest_offset = float(msg.data)

	def _poll_loop(self) -> None:
		self._poll_serial_distance()
		if self.publish_started:
			return

		if self.latest_distance_cm is None:
			return

		if not self.distance_gate_open and self.latest_distance_cm < self.distance_threshold_cm:
			self.distance_gate_open = True
			self.get_logger().info(
				f"Distance gate opened: {self.latest_distance_cm:.2f} cm < {self.distance_threshold_cm:.2f} cm"
			)

		if not self.distance_gate_open:
			return

		if self.latest_offset is None:
			return

		if abs(self.latest_offset) < self.offset_tolerance:
			self._start_reached_publish()

	def _poll_serial_distance(self) -> None:
		try:
			waiting = self.serial_conn.in_waiting
			if waiting <= 0:
				return
			data = self.serial_conn.read(waiting)
			self.serial_conn.reset_input_buffer()
		except SerialException as exc:
			self.get_logger().error(f"Serial read failed: {exc}")
			return

		if not data:
			return

		chunk = data.decode("utf-8", errors="ignore")
		if not chunk:
			return

		self._rx_buffer = (self._rx_buffer + chunk)[-1024:]
		lines = self._rx_buffer.splitlines()
		if self._rx_buffer and not self._rx_buffer.endswith("\n"):
			self._rx_buffer = lines[-1] if lines else self._rx_buffer
			lines = lines[:-1]
		else:
			self._rx_buffer = ""

		for line in lines:
			line = line.strip()
			if not line:
				continue
			match = self._distance_pattern.search(line)
			if not match:
				continue
			try:
				value = float(match.group(0))
			except ValueError:
				continue
			if value < 7:
				continue
			self.latest_distance_cm = value
			self.get_logger().info(f"Distance: {self.latest_distance_cm:.2f} cm")

	def _start_reached_publish(self) -> None:
		if self.publish_started:
			return
		self.publish_started = True
		self.publish_start_time = time.monotonic()
		self.publish_timer = self.create_timer(self.publish_period_sec, self._publish_reached)
		self.get_logger().info(
			f"Conditions met (distance={self.latest_distance_cm:.2f} cm, offset={self.latest_offset:.3f}). "
			f"Publishing reached=True for {self.publish_duration_sec:.1f}s."
		)

	def _publish_reached(self) -> None:
		msg = Bool()
		msg.data = True
		self.found_pub.publish(msg)

		if self.publish_start_time is None:
			return

		elapsed = time.monotonic() - self.publish_start_time
		if elapsed >= self.publish_duration_sec:
			self.get_logger().info("Reached publish window complete. Shutting down node.")
			self.destroy_node()
			if rclpy.ok():
				rclpy.shutdown()

	def destroy_node(self) -> None:
		if hasattr(self, "publish_timer") and self.publish_timer is not None:
			self.publish_timer.cancel()
		if hasattr(self, "poll_timer") and self.poll_timer is not None:
			self.poll_timer.cancel()
		if hasattr(self, "serial_conn") and self.serial_conn is not None:
			self.serial_conn.close()
		super().destroy_node()


def main(args=None) -> None:
	rclpy.init(args=args)
	node = None
	try:
		node = DistanceReachedNode()
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		if node is not None and node.context.ok():
			node.destroy_node()
		if rclpy.ok():
			rclpy.shutdown()


if __name__ == "__main__":
	main()
