import time
from threading import Thread

import rclpy
from rclpy.node import Node
from serial import Serial, SerialException
from std_msgs.msg import Bool


class RoboControlNode(Node):
	def __init__(self) -> None:
		super().__init__("robo_control")

		self.declare_parameter("reached_topic", "reached")
		self.declare_parameter("serial_port", "/dev/arduino-mega")
		self.declare_parameter("baud_rate", 115200)

		self.reached_topic = self.get_parameter("reached_topic").get_parameter_value().string_value
		self.serial_port = self.get_parameter("serial_port").get_parameter_value().string_value
		self.baud_rate = int(self.get_parameter("baud_rate").get_parameter_value().integer_value)

		# Placeholder commands and delays. Replace commands as needed.
		self.command_sequence = [
            ("J:0,0,0,0,0,0", 1),
            ("J:0,0,0,0,0,1000", 2),
			("J:0,1400,300,-900,0,1000", 5),
			("J:0,1400,300,-900,0,100", 3),
			("J:0,0,0,-1500,0,100", 4),
			("J:0,0,0,-1500,0,1000", 3),
			("J:0,0,0,0,0,0", 2),
		]

		self.sequence_started = False
		self.sequence_done = False

		self.create_subscription(Bool, self.reached_topic, self._reached_cb, 10)
		self.get_logger().info(
			f"robo_control is waiting on '{self.reached_topic}'. Will send commands to {self.serial_port} after reached=True."
		)

	def _reached_cb(self, msg: Bool) -> None:
		if not msg.data:
			return
		if self.sequence_started:
			return

		self.sequence_started = True
		self.get_logger().info("Received reached=True. Starting serial command sequence.")
		Thread(target=self._run_sequence, daemon=True).start()

	def _run_sequence(self) -> None:
		ser = None
		try:
			ser = Serial(self.serial_port, self.baud_rate, timeout=1)
			for command, delay_sec in self.command_sequence:
				payload = f"{command}\n".encode("utf-8")
				ser.write(payload)
				ser.flush()
				self.get_logger().info(f"Sent serial command: {command}")
				time.sleep(max(0.0, float(delay_sec)))
			self.sequence_done = True
			self.get_logger().info("Serial command sequence complete.")
		except SerialException as exc:
			self.get_logger().error(f"Serial sequence failed: {exc}")
		finally:
			time.sleep(5);
			if ser is not None:
				ser.close()

	def destroy_node(self) -> None:
		super().destroy_node()


def main(args=None) -> None:
	rclpy.init(args=args)
	node = None
	try:
		node = RoboControlNode()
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
