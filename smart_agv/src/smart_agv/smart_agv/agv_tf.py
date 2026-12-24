
import math
import rclpy

from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


class AGVTransform(Node):

    def __init__(self):
        super().__init__('agv_tf')

        # ==================================
        # IMU mounting parameters
        # ==================================

        self.declare_parameter('imu_x', 0.0)
        self.declare_parameter('imu_y', 0.0)
        self.declare_parameter('imu_z', 0.309)

        self.declare_parameter('imu_roll', 0.0)
        self.declare_parameter('imu_pitch', 0.0)
        self.declare_parameter('imu_yaw', 0.0)

        # ==================================
        # LiDAR mounting parameters
        # ==================================

        self.declare_parameter('lidar_x', 0.17)
        self.declare_parameter('lidar_y', 0.0)
        self.declare_parameter('lidar_z', 0.426)

        self.declare_parameter('lidar_roll', 0.0)
        self.declare_parameter('lidar_pitch', 0.0)
        self.declare_parameter('lidar_yaw', 180.0)

        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('lidar_frame', 'laser')

        self.broadcaster = StaticTransformBroadcaster(self)

        self.publish_transforms()

        self.get_logger().info(
            'Smart AGV Static TF Started'
        )

    def param(self, name):
        return self.get_parameter(name).value

    def quaternion_from_euler(self, roll, pitch, yaw):

        roll = math.radians(roll)
        pitch = math.radians(pitch)
        yaw = math.radians(yaw)

        cr = math.cos(roll / 2)
        sr = math.sin(roll / 2)

        cp = math.cos(pitch / 2)
        sp = math.sin(pitch / 2)

        cy = math.cos(yaw / 2)
        sy = math.sin(yaw / 2)

        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy
        w = cr * cp * cy + sr * sp * sy

        return x, y, z, w

    def create_transform(self, child, prefix):

        tf = TransformStamped()

        tf.header.stamp = (
            self.get_clock().now().to_msg()
        )

        tf.header.frame_id = self.param('base_frame')
        tf.child_frame_id = child

        # Position in meters

        tf.transform.translation.x = self.param(
            prefix + '_x'
        )

        tf.transform.translation.y = self.param(
            prefix + '_y'
        )

        tf.transform.translation.z = self.param(
            prefix + '_z'
        )

        # Orientation in degrees

        q = self.quaternion_from_euler(
            self.param(prefix + '_roll'),
            self.param(prefix + '_pitch'),
            self.param(prefix + '_yaw')
        )

        tf.transform.rotation.x = q[0]
        tf.transform.rotation.y = q[1]
        tf.transform.rotation.z = q[2]
        tf.transform.rotation.w = q[3]

        return tf

    def publish_transforms(self):

        imu_tf = self.create_transform(
            self.param('imu_frame'),
            'imu'
        )

        lidar_tf = self.create_transform(
            self.param('lidar_frame'),
            'lidar'
        )

        self.broadcaster.sendTransform([
            imu_tf,
            lidar_tf
        ])

        self.get_logger().info(
            'Published base_link -> imu_link'
        )

        self.get_logger().info(
            'Published base_link -> laser'
        )


def main(args=None):

    rclpy.init(args=args)

    node = AGVTransform()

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
