
import time
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ds4_driver_msgs.msg import Status
from geometry_msgs.msg import Twist


class DS4Controller(Node):

    def __init__(self):
        super().__init__('ds4_controller')

        # Robot configuration
        self.max_linear_speed = 0.3
        self.max_angular_speed = 0.5
        self.deadzone = 0.05
        self.timeout = 0.25

        self.last_received = None
        self.armed = False
        self.cmd = Twist()

        # Subscribe to DS4 controller
        self.subscription = self.create_subscription(
            Status,
            '/status',
            self.ds4_callback,
            qos_profile_sensor_data
        )

        # Publish robot velocity
        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Publish at 20 Hz
        self.timer = self.create_timer(
            0.05,
            self.publish_velocity
        )

        self.get_logger().info(
            'Smart AGV DS4 Controller Started'
        )

    def apply_deadzone(self, value):
        if abs(value) < self.deadzone:
            return 0.0

        return max(-1.0, min(1.0, value))

    def ds4_callback(self, msg):

        now = time.monotonic()

        if (self.last_received is None or
                now - self.last_received > self.timeout):
            self.armed = False

        self.last_received = now

        # Read joystick values
        left_y = self.apply_deadzone(
            msg.axis_left_y
        )

        right_x = self.apply_deadzone(
            msg.axis_right_x
        )

        # Circle button: software stop
        if msg.button_circle:
            self.armed = False
            self.cmd = Twist()
            return

        # L1 released: stop movement
        if not msg.button_l1:
            self.cmd = Twist()

            # Require neutral joystick before enabling
            self.armed = (
                left_y == 0.0 and right_x == 0.0
            )
            return

        # Prevent automatic restart after disconnect
        if not self.armed:
            self.cmd = Twist()
            return

        # Calculate robot velocity
        self.cmd.linear.x = (
            left_y * self.max_linear_speed
        )

        self.cmd.angular.z = (
            right_x * self.max_angular_speed
        )

    def publish_velocity(self):

        # Bluetooth communication watchdog
        if (
            self.last_received is None or
            time.monotonic() - self.last_received
            > self.timeout
        ):
            self.cmd = Twist()
            self.armed = False

        self.publisher.publish(self.cmd)


def main(args=None):

    rclpy.init(args=args)
    node = DS4Controller()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
