
import math
import time
import struct
import subprocess
import re

import can
import rclpy

from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray


class VESCDiffDrive(Node):

    def __init__(self):
        super().__init__('vesc_diff_drive')

        # =====================================
        # 1. CAN CONFIGURATION
        # =====================================
        self.CAN_CHANNEL = 'can1'
        self.CAN_BITRATE = 1000000

        self.IP_COMMAND = '/usr/sbin/ip'

        self.CAN_PACKET_SET_RPM = 3
        self.CAN_PACKET_STATUS_1 = 9

        # =====================================
        # 2. MOTOR CONFIGURATION
        # =====================================
        self.LEFT_ID = 10
        self.RIGHT_ID = 12

        self.LEFT_DIR = 1
        self.RIGHT_DIR = -1

        self.POLE_PAIRS = 7

        # Motor 50 REV = Wheel 1 REV
        self.GEAR_RATIO = 50.0

        # =====================================
        # 3. ROBOT DIMENSIONS
        # =====================================

        # Wheel radius: 60 mm
        self.WHEEL_RADIUS = 0.06

        # Distance between left and right wheels
        self.WHEEL_SEPARATION = 0.40

        # =====================================
        # 4. SPEED AND SAFETY SETTINGS
        # =====================================
        self.MAX_LINEAR = 0.15
        self.MAX_ANGULAR = 0.30
        self.MAX_WHEEL_SPEED = 0.20

        self.MAX_CURRENT = 40.0

        self.CMD_TIMEOUT = 0.25
        self.FB_TIMEOUT = 0.50

        self.SEND_HZ = 50.0

        # =====================================
        # 5. ROS PARAMETERS
        # =====================================

        self.declare_parameter('dry_run', True)
        self.declare_parameter('single_motor', False)

        self.dry_run = self.get_parameter(
            'dry_run'
        ).value

        self.single_motor = self.get_parameter(
            'single_motor'
        ).value

        if self.single_motor:
            self.motor_ids = [self.LEFT_ID]
        else:
            self.motor_ids = [
                self.LEFT_ID,
                self.RIGHT_ID
            ]

        # =====================================
        # 6. CONTROL VARIABLES
        # =====================================

        self.linear = 0.0
        self.angular = 0.0

        self.last_cmd = None
        self.last_print = 0.0

        self.ready = False
        self.fault = False

        self.can_tx_failed = False
        self.had_feedback = False

        self.bus = None
        self.timer = None
        self.can_managed = False

        self.feedback = {
            vid: None
            for vid in self.motor_ids
        }

        # =====================================
        # 7. ROS SUBSCRIBER
        # =====================================

        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            1
        )

        # =====================================
        # 8. ROS PUBLISHERS
        # =====================================

        # Commanded motor ERPM
        self.target_pub = self.create_publisher(
            Float32MultiArray,
            '/motor/target_erpm',
            10
        )

        # Actual VESC feedback
        self.feedback_pub = self.create_publisher(
            Float32MultiArray,
            '/motor/feedback',
            10
        )

        # Two-wheel velocity feedback
        self.wheel_vel_pub = self.create_publisher(
            Float32MultiArray,
            '/wheel/velocity',
            10
        )

        # Single-motor velocity feedback
        self.test_vel_pub = self.create_publisher(
            Float32MultiArray,
            '/motor/test_velocity',
            10
        )

        # =====================================
        # 9. AUTOMATIC CAN INITIALIZATION
        # =====================================

        try:

            if not self.dry_run:

                self.setup_can()

                self.bus = can.interface.Bus(
                    interface='socketcan',
                    channel=self.CAN_CHANNEL
                )

                self.get_logger().info(
                    'SocketCAN connected successfully'
                )

            else:

                self.get_logger().warn(
                    'SIMULATION MODE: CAN disabled'
                )

            # =================================
            # 10. CONTROL TIMER
            # =================================

            self.steady_clock = Clock(
                clock_type=ClockType.STEADY_TIME
            )

            self.timer = self.create_timer(
                1.0 / self.SEND_HZ,
                self.control_loop,
                clock=self.steady_clock
            )

        except Exception:

            self.close()
            raise

        # =====================================
        # STARTUP INFORMATION
        # =====================================

        self.get_logger().info(
            '===================================='
        )

        self.get_logger().info(
            'RoboCAM VESC Differential Drive V2.0'
        )

        self.get_logger().info(
            f'CAN: {self.CAN_CHANNEL}'
        )

        self.get_logger().info(
            f'Bitrate: {self.CAN_BITRATE}'
        )

        self.get_logger().info(
            f'Active VESC IDs: {self.motor_ids}'
        )

        self.get_logger().info(
            f'Gear ratio: {self.GEAR_RATIO}:1'
        )

        self.get_logger().info(
            f'Dry run: {self.dry_run}'
        )

        self.get_logger().info(
            f'Single motor: {self.single_motor}'
        )

        self.get_logger().info(
            '===================================='
        )

    # =========================================
    # AUTOMATIC CAN SETUP
    # =========================================

    def setup_can(self):

        channel = self.CAN_CHANNEL

        result = subprocess.check_output(
            [
                self.IP_COMMAND,
                '-details',
                'link',
                'show',
                channel
            ],
            text=True
        )

        match = re.search(
            r'<([^>]+)>',
            result
        )

        if match is None:
            raise RuntimeError(
                'Cannot read CAN interface flags'
            )

        flags = match.group(1).split(',')

        if 'UP' not in flags:

            self.get_logger().info(
                f'{channel} is DOWN. Initializing...'
            )

            subprocess.run(
                [
                    'sudo', '-n',
                    self.IP_COMMAND,
                    'link', 'set',
                    channel,
                    'type', 'can',
                    'bitrate',
                    str(self.CAN_BITRATE)
                ],
                check=True,
                timeout=5.0
            )

            subprocess.run(
                [
                    'sudo', '-n',
                    self.IP_COMMAND,
                    'link', 'set',
                    channel, 'up'
                ],
                check=True,
                timeout=5.0
            )

            self.can_managed = True

            time.sleep(0.3)

        result = subprocess.check_output(
            [
                self.IP_COMMAND,
                '-details',
                'link',
                'show',
                channel
            ],
            text=True
        )

        if not re.search(
            rf'\bbitrate\s+{self.CAN_BITRATE}\b',
            result
        ):
            raise RuntimeError(
                'Incorrect CAN bitrate'
            )

        if 'can state ERROR-ACTIVE' not in result:

            raise RuntimeError(
                'CAN bus is not ready. Check interface.'
            )

        self.can_managed = True

        self.get_logger().info(
            f'{channel} UP successfully'
        )

    # =========================================
    # RECEIVE CMD_VEL
    # =========================================

    def cmd_callback(self, msg):

        now = time.monotonic()

        if (
            self.last_cmd is None or
            now - self.last_cmd > self.CMD_TIMEOUT
        ):
            self.ready = False

        self.last_cmd = now

        v = msg.linear.x
        y = msg.linear.y
        w = msg.angular.z

        # Reject invalid values
        if not all(
            math.isfinite(value)
            for value in (v, y, w)
        ):

            self.stop_command()
            self.ready = False
            return

        # Differential-drive robot cannot strafe
        if abs(y) > 0.001:

            self.stop_command()
            self.ready = False
            return

        # Stop if motor fault exists
        if self.fault:

            self.stop_command()
            self.ready = False
            return

        # Require valid VESC feedback
        if not self.feedback_is_fresh():

            self.stop_command()
            self.ready = False
            return

        # Neutral command required before movement
        if abs(v) < 0.001 and abs(w) < 0.001:

            self.stop_command()
            self.ready = True
            return

        if not self.ready:

            self.stop_command()
            return

        # Limit linear velocity
        self.linear = max(
            -self.MAX_LINEAR,
            min(self.MAX_LINEAR, v)
        )

        # Limit angular velocity
        self.angular = max(
            -self.MAX_ANGULAR,
            min(self.MAX_ANGULAR, w)
        )

    # =========================================
    # DIFFERENTIAL DRIVE CALCULATION
    # =========================================

    def calculate_erpm(self):

        v = self.linear
        w = self.angular

        half = self.WHEEL_SEPARATION / 2.0

        # Wheel linear velocity in m/s
        vl = v - w * half
        vr = v + w * half

        # Limit maximum wheel velocity
        peak = max(abs(vl), abs(vr))

        if peak > self.MAX_WHEEL_SPEED:

            scale = self.MAX_WHEEL_SPEED / peak

            vl *= scale
            vr *= scale

        # Convert m/s to wheel RPM
        factor = 60.0 / (
            2.0 * math.pi * self.WHEEL_RADIUS
        )

        left_wheel_rpm = vl * factor
        right_wheel_rpm = vr * factor

        # Wheel RPM -> Motor RPM -> ERPM
        left_erpm = int(
            left_wheel_rpm *
            self.GEAR_RATIO *
            self.POLE_PAIRS *
            self.LEFT_DIR
        )

        right_erpm = int(
            right_wheel_rpm *
            self.GEAR_RATIO *
            self.POLE_PAIRS *
            self.RIGHT_DIR
        )

        # Single-motor bench testing
        if self.single_motor:
            right_erpm = 0

        return left_erpm, right_erpm

    # =========================================
    # SEND VESC CAN COMMAND
    # =========================================

    def send_erpm(self, vesc_id, erpm):

        if self.dry_run:
            return

        if self.bus is None:
            return

        if vesc_id not in self.motor_ids:
            return

        arbitration_id = (
            (self.CAN_PACKET_SET_RPM << 8)
            | vesc_id
        )

        msg = can.Message(
            arbitration_id=arbitration_id,
            is_extended_id=True,
            data=struct.pack(
                '>i',
                int(erpm)
            )
        )

        self.bus.send(
            msg,
            timeout=0.005
        )

    # =========================================
    # RECEIVE VESC FEEDBACK
    # =========================================

    def read_feedback(self):

        if self.dry_run or self.bus is None:
            return

        for _ in range(50):

            msg = self.bus.recv(timeout=0.0)

            if msg is None:
                break

            if msg.is_error_frame:

                self.trip_fault(
                    'CAN error frame received'
                )

                continue

            if (
                not msg.is_extended_id or
                msg.is_remote_frame or
                len(msg.data) != 8
            ):
                continue

            command = msg.arbitration_id >> 8

            vesc_id = (
                msg.arbitration_id & 0xFF
            )

            if command != self.CAN_PACKET_STATUS_1:
                continue

            if vesc_id not in self.feedback:
                continue

            # Decode VESC STATUS 1
            erpm, current, duty = struct.unpack(
                '>ihh',
                bytes(msg.data)
            )

            current = current / 10.0
            duty = duty / 1000.0

            self.feedback[vesc_id] = (
                erpm,
                current,
                duty,
                time.monotonic()
            )

            # Overcurrent protection
            if abs(current) > self.MAX_CURRENT:

                self.trip_fault(
                    f'VESC {vesc_id} overcurrent: '
                    f'{current:.2f} A'
                )

    # =========================================
    # CHECK VESC FEEDBACK
    # =========================================

    def feedback_is_fresh(self):

        if self.dry_run:
            return True

        now = time.monotonic()

        for fb in self.feedback.values():

            if fb is None:
                return False

            if now - fb[3] > self.FB_TIMEOUT:
                return False

        return True

    # =========================================
    # CONVERT ERPM TO ACTUAL VELOCITY
    # =========================================

    def convert_feedback(self, vesc_id):

        erpm, current, duty, timestamp = (
            self.feedback[vesc_id]
        )

        direction = (
            self.LEFT_DIR
            if vesc_id == self.LEFT_ID
            else self.RIGHT_DIR
        )

        # Motor mechanical RPM
        motor_rpm = (
            erpm / self.POLE_PAIRS
        )

        # Wheel RPM
        wheel_rpm = (
            motor_rpm / self.GEAR_RATIO
        )

        # Wheel angular velocity: rad/s
        wheel_rad_s = (
            wheel_rpm *
            2.0 * math.pi / 60.0
        ) * direction

        # Wheel linear velocity: m/s
        wheel_m_s = (
            wheel_rad_s * self.WHEEL_RADIUS
        )

        return (
            erpm,
            motor_rpm,
            wheel_rpm,
            wheel_rad_s,
            wheel_m_s,
            current,
            duty
        )

    # =========================================
    # PUBLISH ORIGINAL MOTOR FEEDBACK
    # =========================================

    def publish_feedback(self):

        if self.dry_run:
            return

        if not self.feedback_is_fresh():
            return

        data = []

        for vid in self.motor_ids:

            (
                erpm,
                motor_rpm,
                wheel_rpm,
                wheel_rad_s,
                wheel_m_s,
                current,
                duty
            ) = self.convert_feedback(vid)

            data.extend([
                float(erpm),
                float(wheel_rpm),
                float(current),
                float(duty)
            ])

        msg = Float32MultiArray()
        msg.data = data

        self.feedback_pub.publish(msg)

    # =========================================
    # SINGLE MOTOR TEST VELOCITY
    # =========================================

    def publish_test_velocity(self):

        if self.dry_run:
            return

        if not self.single_motor:
            return

        if not self.feedback_is_fresh():
            return

        (
            erpm,
            motor_rpm,
            wheel_rpm,
            wheel_rad_s,
            wheel_m_s,
            current,
            duty
        ) = self.convert_feedback(
            self.LEFT_ID
        )

        msg = Float32MultiArray()

        msg.data = [
            float(erpm),
            float(motor_rpm),
            float(wheel_rpm),
            float(wheel_rad_s),
            float(wheel_m_s)
        ]

        self.test_vel_pub.publish(msg)

    # =========================================
    # TWO-WHEEL VELOCITY FOR ODOMETRY
    # =========================================

    def publish_wheel_velocity(self):

        if self.dry_run or self.single_motor:
            return

        if not self.feedback_is_fresh():
            return

        left = self.convert_feedback(
            self.LEFT_ID
        )

        right = self.convert_feedback(
            self.RIGHT_ID
        )

        # Wheel angular velocity: rad/s
        wl = left[3]
        wr = right[3]

        # Wheel linear velocity: m/s
        vl = left[4]
        vr = right[4]

        # Actual robot linear velocity
        v = (vl + vr) / 2.0

        # Actual robot angular velocity
        w = (
            (vr - vl) /
            self.WHEEL_SEPARATION
        )

        msg = Float32MultiArray()

        msg.data = [
            float(wl),
            float(wr),
            float(vl),
            float(vr),
            float(v),
            float(w)
        ]

        self.wheel_vel_pub.publish(msg)

    # =========================================
    # MOTOR SAFETY FAULT
    # =========================================

    def trip_fault(self, reason):

        if not self.fault:

            self.get_logger().error(
                f'MOTOR FAULT: {reason}'
            )

        self.fault = True
        self.ready = False

        self.stop_command()

    # =========================================
    # STOP VELOCITY COMMAND
    # =========================================

    def stop_command(self):

        self.linear = 0.0
        self.angular = 0.0

    # =========================================
    # STOP ALL ACTIVE MOTORS
    # =========================================

    def stop_motors(self):

        self.stop_command()
        self.ready = False

        if self.dry_run or self.bus is None:
            return

        if not self.had_feedback:
            return

        for vid in self.motor_ids:

            try:

                self.send_erpm(vid, 0)

            except (can.CanError, OSError):

                # A failed CAN link cannot guarantee
                # delivery of a stop command.
                pass

    # =========================================
    # MAIN CONTROL LOOP - 50 Hz
    # =========================================

    def control_loop(self):

        now = time.monotonic()

        try:

            # Read actual CAN feedback
            self.read_feedback()

            fresh = self.feedback_is_fresh()

            if fresh:
                self.had_feedback = True

            # ROS command watchdog
            if (
                self.last_cmd is None or
                now - self.last_cmd > self.CMD_TIMEOUT
            ):

                self.stop_command()
                self.ready = False

            # VESC feedback watchdog
            if not fresh:

                if (
                    self.had_feedback and
                    (self.linear != 0.0 or
                     self.angular != 0.0)
                ):

                    self.trip_fault(
                        'VESC feedback timeout'
                    )

                self.stop_command()
                self.ready = False

            # Motor fault protection
            if self.fault or self.can_tx_failed:

                self.stop_command()
                self.ready = False

            # Calculate target motor ERPM
            left_erpm, right_erpm = (
                self.calculate_erpm()
            )

            # Send CAN command only after feedback
            # has been successfully established.
            if (
                not self.dry_run and
                self.had_feedback and
                not self.can_tx_failed
            ):

                self.send_erpm(
                    self.LEFT_ID,
                    left_erpm
                )

                if not self.single_motor:

                    self.send_erpm(
                        self.RIGHT_ID,
                        right_erpm
                    )

            # Publish target ERPM
            target = Float32MultiArray()

            target.data = [
                float(left_erpm),
                float(right_erpm)
            ]

            self.target_pub.publish(target)

            # Publish all actual feedback topics
            self.publish_feedback()
            self.publish_test_velocity()
            self.publish_wheel_velocity()

            # Print status every 1 second
            if now - self.last_print >= 1.0:

                self.print_status(
                    left_erpm,
                    right_erpm
                )

                self.last_print = now

        except (can.CanError, OSError) as error:

            if not self.can_tx_failed:

                self.can_tx_failed = True

                self.trip_fault(
                    str(error)
                )

                # One bounded stop attempt.
                self.stop_motors()

                self.get_logger().error(
                    'CAN transmission disabled. '
                    'Check CAN bus and restart node.'
                )

    # =========================================
    # PRINT MOTOR STATUS
    # =========================================

    def print_status(self, left_erpm, right_erpm):

        self.get_logger().info(
            f'CMD V={self.linear:.3f} m/s | '
            f'W={self.angular:.3f} rad/s | '
            f'L={left_erpm} ERPM | '
            f'R={right_erpm} ERPM | '
            f'Feedback={self.feedback_is_fresh()} | '
            f'Fault={self.fault}'
        )

        if self.dry_run:
            return

        if not self.feedback_is_fresh():

            missing = []

            now = time.monotonic()

            for vid, fb in self.feedback.items():

                if (
                    fb is None or
                    now - fb[3] > self.FB_TIMEOUT
                ):
                    missing.append(vid)

            self.get_logger().warn(
                f'Waiting for VESC feedback: {missing}'
            )

            return

        for vid in self.motor_ids:

            (
                erpm,
                motor_rpm,
                wheel_rpm,
                wheel_rad_s,
                wheel_m_s,
                current,
                duty
            ) = self.convert_feedback(vid)

            self.get_logger().info(
                f'FB ID={vid} | '
                f'ERPM={erpm} | '
                f'Motor={motor_rpm:.2f} RPM | '
                f'Wheel={wheel_rpm:.2f} RPM | '
                f'{wheel_rad_s:.3f} rad/s | '
                f'{wheel_m_s:.3f} m/s | '
                f'I={current:.2f} A | '
                f'Duty={duty:.3f}'
            )

        # Actual robot speed requires two wheels
        if not self.single_motor:

            left = self.convert_feedback(
                self.LEFT_ID
            )

            right = self.convert_feedback(
                self.RIGHT_ID
            )

            actual_v = (
                left[4] + right[4]
            ) / 2.0

            actual_w = (
                (right[4] - left[4]) /
                self.WHEEL_SEPARATION
            )

            self.get_logger().info(
                f'ACTUAL ROBOT | '
                f'V={actual_v:.3f} m/s | '
                f'W={actual_w:.3f} rad/s'
            )

    # =========================================
    # AUTOMATIC SHUTDOWN
    # =========================================

    def close(self):

        if self.timer is not None:
            self.timer.cancel()

        print('\nStopping VESC controller...')

        if self.bus is not None:

            try:

                # Repeat stop commands when CAN
                # transmission is still operational.
                count = (
                    1 if self.can_tx_failed else 10
                )

                for _ in range(count):

                    self.stop_motors()
                    time.sleep(0.02)

            finally:

                try:
                    self.bus.shutdown()

                except (can.CanError, OSError) as error:

                    print(
                        f'SocketCAN shutdown: {error}'
                    )

                finally:
                    self.bus = None

        # Automatically disable CAN1
        if not self.dry_run and self.can_managed:

            try:

                subprocess.run(
                    [
                        'sudo', '-n',
                        self.IP_COMMAND,
                        'link', 'set',
                        self.CAN_CHANNEL,
                        'down'
                    ],
                    check=True,
                    timeout=5.0
                )

                print(
                    f'{self.CAN_CHANNEL} '
                    'DOWN successfully'
                )

                self.can_managed = False

            except Exception as error:

                print(
                    f'CAN shutdown failed: {error}'
                )

        print('VESC controller stopped')


# =============================================
# MAIN
# =============================================

def main(args=None):

    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO
    )

    node = None

    try:

        node = VESCDiffDrive()

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        try:

            if node is not None:
                node.close()

        finally:

            if node is not None:
                node.destroy_node()

            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
