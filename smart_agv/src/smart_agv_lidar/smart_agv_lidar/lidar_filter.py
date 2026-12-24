
import math
import copy
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class LidarFilter(Node):

    def __init__(self):
        super().__init__('lidar_filter')

        # Scan configuration in degrees
        self.declare_parameter('center_angle', 180.0)
        self.declare_parameter('scan_width', 180.0)

        # Receive original 360-degree scan
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        # Publish filtered scan
        self.scan_pub = self.create_publisher(
            LaserScan,
            '/scan_180',
            qos_profile_sensor_data
        )

        self.get_logger().info(
            'Smart AGV LiDAR Filter Started'
        )

    def scan_callback(self, msg):

        center = self.get_parameter(
            'center_angle'
        ).value

        width = self.get_parameter(
            'scan_width'
        ).value

        if not math.isfinite(center):
            return

        if not 0.0 < width <= 360.0:
            return

        output = copy.deepcopy(msg)

        ranges = list(msg.ranges)
        intensities = list(msg.intensities)

        for i in range(len(ranges)):

            # Calculate scan angle in radians
            angle = (
                msg.angle_min
                + i * msg.angle_increment
            )

            # Convert to degrees
            degree = math.degrees(angle)

            # Normalize to -180 to +180
            relative = (
                (degree - center + 180.0)
                % 360.0
            ) - 180.0

            # Remove unwanted measurements
            if abs(relative) > width / 2.0:

                ranges[i] = float('nan')

                if len(intensities) == len(ranges):
                    intensities[i] = 0.0

        output.ranges = ranges
        output.intensities = intensities

        # Publish filtered LaserScan
        self.scan_pub.publish(output)


def main(args=None):

    rclpy.init(args=args)

    node = LidarFilter()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
