"""Publish synthetic encoder feedback only on a dedicated visualization topic."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


def main(args=None):
    rclpy.init(args=args)
    node = Node('wheel_demo')
    radius = node.declare_parameter('radius', 0.075).value
    track = node.declare_parameter('track', 0.365).value
    pub = node.create_publisher(Float32MultiArray, '/demo/wheel_velocity', 1)
    start = node.get_clock().now()

    def tick():
        t = ((node.get_clock().now() - start).nanoseconds * 1e-9) % 16
        # Four seconds each forward, reverse, turn left and turn right.
        v, w = [(0.1, 0.), (-0.1, 0.), (0., 0.4), (0., -0.4)][int(t // 4)]
        left, right = v - w*track/2, v + w*track/2
        pub.publish(Float32MultiArray(data=[left/radius, right/radius, left, right, v, w]))

    node.create_timer(0.025, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
