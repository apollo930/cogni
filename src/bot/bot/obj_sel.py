import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String


class ObjectSelectorNode(Node):
	def __init__(self) -> None:
		super().__init__('object_selector')
		target_qos = QoSProfile(depth=1)
		target_qos.history = QoSHistoryPolicy.KEEP_LAST
		target_qos.reliability = QoSReliabilityPolicy.RELIABLE
		target_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
		self.publisher_ = self.create_publisher(String, 'obj', target_qos)
		self.allowed_objects = {'bottle', 'cup', 'ball'}
		self.get_logger().info(
			'Object selector started. Allowed values: bottle, cup, ball'
		)

	def run_input_loop(self) -> None:
		while rclpy.ok():
			try:
				user_input = input('Enter object (bottle/cup/ball): ').strip().lower()
			except EOFError:
				self.get_logger().info('Input stream closed. Shutting down node.')
				break

			if user_input not in self.allowed_objects:
				self.get_logger().warn(
					'Invalid input. Please enter one of: bottle, cup, ball'
				)
				continue

			msg = String()
			msg.data = user_input
			self.publisher_.publish(msg)
			self.get_logger().info(f'Published on "obj": {msg.data}')


def main(args=None) -> None:
	rclpy.init(args=args)
	node = ObjectSelectorNode()

	try:
		node.run_input_loop()
	except KeyboardInterrupt:
		node.get_logger().info('Keyboard interrupt received. Exiting.')
	finally:
		node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	main()
