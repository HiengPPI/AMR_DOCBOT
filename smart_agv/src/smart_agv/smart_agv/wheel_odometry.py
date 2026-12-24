"""Integrate measured differential-drive velocities from vesc_diff_drive."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster


class WheelPose:
    def __init__(self, max_gap):
        if not math.isfinite(max_gap) or max_gap <= 0:
            raise ValueError('max_gap must be positive and finite')
        self.max_gap = max_gap
        self.previous = None
        self.angles = [0.0, 0.0]
        self.x = self.y = self.yaw = 0.0

    def update(self, stamp_ns, data):
        # Driver layout: wl, wr, vl, vr, measured body speed and yaw rate.
        if len(data) != 6 or not all(map(math.isfinite, data)):
            self.previous = None
            return False
        v, w = data[4:6]
        old = self.previous
        self.previous = (stamp_ns, v, w, data[0], data[1])
        if old is None:
            return True

        dt = (stamp_ns - old[0]) * 1e-9
        if dt <= 0 or dt > self.max_gap:
            # Re-anchor time without inventing travel during a dropout.
            return dt > 0

        for i in range(2):
            self.angles[i] += (old[3+i] + data[i]) * dt / 2
        distance = (old[1] + v) * dt / 2
        turn = (old[2] + w) * dt / 2
        half = turn / 2
        chord = distance * (math.sin(half) / half if half else 1.0)
        self.x += chord * math.cos(self.yaw + half)
        self.y += chord * math.sin(self.yaw + half)
        self.yaw = math.remainder(self.yaw + turn, math.tau)
        return True


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        self.pose = WheelPose(self.declare_parameter('max_gap', 0.25).value)
        self.frame = self.declare_parameter('odom_frame', 'odom').value
        self.base = self.declare_parameter('base_frame', 'base_link').value
        publish_tf = self.declare_parameter('publish_tf', True).value
        self.broadcaster = TransformBroadcaster(self) if publish_tf else None
        self.joints = None
        if self.declare_parameter('publish_joints', False).value:
            self.joints = self.create_publisher(JointState, '/joint_states', 10)
        self.pub = self.create_publisher(Odometry, '/wheel/odom', 10)
        self.create_subscription(Float32MultiArray, '/wheel/velocity', self.receive, 1)

    def receive(self, msg):
        # Float32MultiArray has no header. Use ROS receipt time.
        now = self.get_clock().now()
        if not self.pose.update(now.nanoseconds, msg.data):
            return
        if self.joints:
            joints = JointState()
            joints.header.stamp = now.to_msg()
            joints.name = ['left_wheel_link_joint', 'right_wheel_link_joint']
            joints.position = list(self.pose.angles)
            joints.velocity = list(msg.data[:2])
            self.joints.publish(joints)
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.frame
        odom.child_frame_id = self.base
        pose = odom.pose.pose
        pose.position.x = self.pose.x
        pose.position.y = self.pose.y
        pose.orientation.z = math.sin(self.pose.yaw / 2)
        pose.orientation.w = math.cos(self.pose.yaw / 2)
        odom.twist.twist.linear.x = msg.data[4]
        odom.twist.twist.angular.z = msg.data[5]

        # Initial variance estimates only. Tune with measured wheel slip.
        for i, variance in enumerate((0.05, 0.05, 1e6, 1e6, 1e6, 0.1)):
            odom.pose.covariance[7 * i] = variance
        for i, variance in enumerate((0.01, 1e6, 1e6, 1e6, 1e6, 0.04)):
            odom.twist.covariance[7 * i] = variance
        self.pub.publish(odom)

        if self.broadcaster:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = self.base
            tf.transform.translation.x = pose.position.x
            tf.transform.translation.y = pose.position.y
            tf.transform.rotation = pose.orientation
            self.broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
