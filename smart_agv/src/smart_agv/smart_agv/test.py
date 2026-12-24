import rclpy
from rclpy.node import Node


class TestNode(Node):

    def __init__(self):
        super().__init__('test_node')
        self.get_logger().info('Hello from Smart AGV2!')


def main(args=None):
    rclpy.init(args=args)

    node = TestNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
