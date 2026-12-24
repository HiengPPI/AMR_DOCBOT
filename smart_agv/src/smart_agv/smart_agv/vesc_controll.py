#!/usr/bin/env python3

import math
import struct
import time
import threading

import can
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from rclpy.clock import Clock, ClockType


# =========================================================
# CAN CONFIG
# =========================================================
CAN_IFACE = "socketcan"
CAN_CHANNEL = "can1"
CAN_RECONNECT_PERIOD_S = 1.0


# =========================================================
# VESC CONFIG
# =========================================================
# Use 30 Hz for smoother shared CAN bus with ODrive.
CAN_SEND_HZ = 30

VESC_IDS = {
    "fl": 13,
    "fr": 10,
    "rl": 14,
    "rr": 12,
}

POLE_PAIRS = 7
GEAR_RATIO = 14.0
VESC_EXTENDED_ID = True
CAN_PACKET_SET_RPM = 3


# =========================================================
# PS4 / DRIVE CONFIG
# =========================================================
RAW_REPORT_TOPIC = "/raw_report"

PS4_DEADZONE = 0.1
RAMP_TIME_S = 0.1

DEFAULT_SPEED_MPS = 1.0
DEFAULT_YAW_RATE_RAD_S = 1.0

SPEED_STEP_MPS = 0.1
SPEED_MIN_MPS = 0.1
SPEED_MAX_MPS = 2.0


# =========================================================
# ROBOT GEOMETRY
# =========================================================
WHEEL_RADIUS_M = 0.06
HALF_WHEELBASE_M = 0.255
HALF_TRACK_M = 0.235
ROTATION_ARM_M = HALF_WHEELBASE_M + HALF_TRACK_M

WHEEL_SIGN = {
    "fl": 1.0,
    "fr": 1.0,
    "rl": -1.0,
    "rr": 1.0,
}


# =========================================================
# HELPERS
# =========================================================
def deadzone(v, dz):
    return 0.0 if abs(v) < dz else v


def norm_byte(raw):
    v = (float(raw) - 128.0) / 128.0
    return max(-1.0, min(1.0, v))


def get_bool_attr(obj, names, default=False):
    for name in names:
        if hasattr(obj, name):
            return bool(getattr(obj, name))
    return default


def get_num_attr(obj, names, default=0):
    for name in names:
        if hasattr(obj, name):
            return getattr(obj, name)
    return default


def rads_to_wheel_rpm(rad_s):
    return rad_s * 60.0 / (2.0 * math.pi)


def wheel_rpm_to_motor_rpm(wheel_rpm):
    return wheel_rpm * GEAR_RATIO


def mech_to_erpm(mech_rpm):
    return int(mech_rpm * POLE_PAIRS)


def vesc_arb_id(cmd, vid):
    return (cmd << 8) | (vid & 0xFF)


def make_vesc_rpm_msg(vesc_id, motor_mech_rpm):
    erpm = mech_to_erpm(motor_mech_rpm)

    return can.Message(
        arbitration_id=vesc_arb_id(CAN_PACKET_SET_RPM, vesc_id),
        is_extended_id=VESC_EXTENDED_ID,
        data=struct.pack(">i", int(erpm)),
    )


def mecanum_wheel_speeds(vx, vy, omega, r, a):
    omega = -omega

    w_fl = (vx - vy - a * omega) / r
    w_fr = (vx + vy + a * omega) / r
    w_rl = (vx + vy - a * omega) / r
    w_rr = (vx - vy + a * omega) / r

    return w_fl, w_fr, w_rl, w_rr


# =========================================================
# SAFE SOCKETCAN
# =========================================================
class SafeCANBus:
    def __init__(self, logger):
        self.logger = logger
        self.bus = None
        self.lock = threading.Lock()
        self.last_reconnect_attempt = 0.0
        self.last_error_print = 0.0

    def open(self):
        with self.lock:
            self._close_locked()

            self.bus = can.interface.Bus(
                interface=CAN_IFACE,
                channel=CAN_CHANNEL
            )

            self.logger.info(f"CAN opened: {CAN_IFACE}:{CAN_CHANNEL}")

    def _close_locked(self):
        if self.bus is not None:
            try:
                self.bus.shutdown()
            except Exception:
                pass

        self.bus = None

    def close(self):
        with self.lock:
            self._close_locked()

        self.logger.info("CAN bus closed")

    def try_reconnect(self):
        now = time.time()

        if (now - self.last_reconnect_attempt) < CAN_RECONNECT_PERIOD_S:
            return False

        self.last_reconnect_attempt = now

        try:
            with self.lock:
                self._close_locked()

                self.bus = can.interface.Bus(
                    interface=CAN_IFACE,
                    channel=CAN_CHANNEL
                )

            self.logger.info("CAN reconnect OK")
            return True

        except Exception as e:
            if now - self.last_error_print > 2.0:
                self.logger.error(f"CAN reconnect failed: {e}")
                self.last_error_print = now

            return False

    def send(self, msg):
        if self.bus is None:
            if not self.try_reconnect():
                return False

        with self.lock:
            if self.bus is None:
                return False

            try:
                self.bus.send(msg, timeout=0.005)
                return True

            except Exception as e:
                now = time.time()

                if now - self.last_error_print > 2.0:
                    self.logger.error(f"CAN send failed: {e}")
                    self.logger.error("Keep running. Plug CAN-USB back in; node will reconnect.")
                    self.last_error_print = now

                self._close_locked()
                return False


# =========================================================
# VESC MECANUM NODE
# =========================================================
class VESCMecanumNode(Node):
    def __init__(self):
        super().__init__("vesc_mecanum_node")

        self.declare_parameter('input_mode', 'ps4')
        self.input_mode = self.get_parameter('input_mode').value
        if self.input_mode not in ('ps4', 'web'):
            raise ValueError('input_mode must be ps4 or web')
        self.last_input = None
        self.web_ready = False
        self.last_scan = None
        self.scan_clear = False
        self.can_bus = SafeCANBus(self.get_logger())

        try:
            self.can_bus.open()
        except Exception as e:
            self.get_logger().warning(f"CAN open failed at startup: {e}")
            self.get_logger().warning("Node will keep running and try reconnect on send.")

        self.speed_mps = DEFAULT_SPEED_MPS
        self.yaw_rate = DEFAULT_YAW_RATE_RAD_S
        self.last_buttons = 0

        self.target_rpm = {k: 0.0 for k in VESC_IDS}
        self.cmd_rpm = {k: 0.0 for k in VESC_IDS}
        self.last_log = 0.0

        if self.input_mode == 'ps4':
            from ds4_driver_msgs.msg import Report
            self.create_subscription(Report, RAW_REPORT_TOPIC,
                                     self.ps4_callback, 20)
        else:
            self.create_subscription(Twist, '/cmd_vel_web',
                                     self.web_callback, 1)
            self.create_subscription(LaserScan, '/scan', self.scan_callback,
                                     qos_profile_sensor_data)
            self.get_logger().info('Web mode: fresh full scan and neutral command required')

        self.timer = self.create_timer(
            1.0 / CAN_SEND_HZ,
            self.send_wheel_timer,
            clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

        self.get_logger().info("VESC mecanum node started")
        if self.input_mode == "ps4":
            self.print_map()

    def print_map(self):
        print("\n========== VESC MECANUM NODE ==========")
        print("Left analog stick   -> mecanum move X/Y")
        print("Right analog X      -> mecanum rotate")
        print("D-pad Up            -> increase mecanum speed")
        print("D-pad Down          -> decrease mecanum speed")
        print("Hold R2 + D-pad     -> reserved for ODrive")
        print("R3                  -> no function")
        print("=======================================\n")

    def buttons_to_int(self, b):
        bits = 0

        if b["dpad_u"]:
            bits |= 1 << 0

        if b["dpad_d"]:
            bits |= 1 << 1

        return bits

    def handle_button_edges(self, b):
        cur = self.buttons_to_int(b)
        edge = cur & (~self.last_buttons)
        self.last_buttons = cur

        # If R2 is held, D-pad is reserved for ODrive node.
        if b["r2"]:
            return

        if edge & (1 << 0):
            self.speed_mps = min(
                self.speed_mps + SPEED_STEP_MPS,
                SPEED_MAX_MPS
            )
            print(f"[VESC] speed={self.speed_mps:.2f} m/s")

        if edge & (1 << 1):
            self.speed_mps = max(
                self.speed_mps - SPEED_STEP_MPS,
                SPEED_MIN_MPS
            )
            print(f"[VESC] speed={self.speed_mps:.2f} m/s")

    def parse_r2(self, report):
        r2_button = get_bool_attr(
            report,
            ["button_r2", "r2"],
            False
        )

        r2_analog = get_num_attr(
            report,
            [
                "right_trigger_analog",
                "r2_analog",
                "analog_r2",
                "right_trigger"
            ],
            0
        )

        try:
            return r2_button or int(r2_analog) > 20
        except Exception:
            return r2_button

    def ps4_callback(self, report):
        self.last_input = time.monotonic()
        lx = deadzone(norm_byte(report.left_analog_x), PS4_DEADZONE)
        ly = deadzone(norm_byte(report.left_analog_y), PS4_DEADZONE)
        rx = deadzone(norm_byte(report.right_analog_x), PS4_DEADZONE)

        vx = -ly * self.speed_mps
        vy = -lx * self.speed_mps
        omega = rx * self.yaw_rate

        buttons = {
            "dpad_u": get_bool_attr(
                report,
                ["dpad_up", "button_dpad_up"],
                False
            ),
            "dpad_d": get_bool_attr(
                report,
                ["dpad_down", "button_dpad_down"],
                False
            ),
            "r2": self.parse_r2(report),
        }

        self.handle_button_edges(buttons)

        self.set_target(vx, vy, omega)

    def scan_callback(self, msg):
        # Conservative all-direction proximity inhibit, NOT safety-rated.
        self.last_scan = time.monotonic()
        if (len(msg.ranges) < 2 or not math.isfinite(msg.angle_increment)
                or abs(msg.angle_increment) * (len(msg.ranges)-1) < math.radians(350)
                or not math.isfinite(msg.range_min) or not math.isfinite(msg.range_max)
                or not 0 <= msg.range_min < msg.range_max or msg.range_max < 0.45):
            self.scan_clear = False
            return
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        self.scan_clear = bool(valid) and min(valid) > 0.45

    def scan_ok(self, now):
        return (self.last_scan is not None and now - self.last_scan <= 0.5
                and self.scan_clear)

    def clear_motion(self):
        for key in VESC_IDS:
            self.target_rpm[key] = self.cmd_rpm[key] = 0.0

    def web_callback(self, msg):
        now = time.monotonic()
        if self.last_input is None or now - self.last_input > 0.25:
            self.web_ready = False
        self.last_input = now
        vx, vy, omega = msg.linear.x, msg.linear.y, msg.angular.z
        if not all(math.isfinite(v) for v in (vx, vy, omega)) or not self.scan_ok(now):
            self.web_ready = False
            self.clear_motion()
            return
        if vx == vy == omega == 0.0:
            self.web_ready = True
            self.clear_motion()
            return
        if not self.web_ready:
            self.clear_motion()
            return
        scale = max(1.0, math.hypot(vx, vy) / 0.30)
        # Existing mecanum math inverts yaw internally. Convert ROS +CCW
        # to the original PS4 convention (positive raw right stick).
        self.set_target(vx/scale, vy/scale, -max(-0.5, min(0.5, omega)))

    def set_target(self, vx, vy, omega):
        w_fl, w_fr, w_rl, w_rr = mecanum_wheel_speeds(
            vx,
            vy,
            omega,
            WHEEL_RADIUS_M,
            ROTATION_ARM_M
        )

        wheel_map = {
            "fl": w_fl,
            "fr": w_fr,
            "rl": w_rl,
            "rr": w_rr,
        }

        for key, w_rad_s in wheel_map.items():
            wheel_rpm = rads_to_wheel_rpm(w_rad_s) * WHEEL_SIGN[key]
            self.target_rpm[key] = wheel_rpm

    def apply_ramp(self, dt):
        for key in VESC_IDS:
            target = self.target_rpm[key]
            cmd = self.cmd_rpm[key]

            if RAMP_TIME_S <= 0.0:
                self.cmd_rpm[key] = target
                continue

            diff = target - cmd
            step = (diff / RAMP_TIME_S) * dt

            if abs(diff) < 0.5:
                self.cmd_rpm[key] = target
            else:
                self.cmd_rpm[key] += step

    def send_wheel_timer(self):
        dt = 1.0 / CAN_SEND_HZ
        now = time.monotonic()
        if (self.last_input is None or now - self.last_input > 0.25
                or (self.input_mode == 'web' and not self.scan_ok(now))):
            self.web_ready = False
            self.clear_motion()
        self.apply_ramp(dt)

        rows = []
        do_log = (time.time() - self.last_log) > 0.7

        for key, vesc_id in VESC_IDS.items():
            wheel_rpm = self.cmd_rpm[key]
            motor_rpm = wheel_rpm_to_motor_rpm(wheel_rpm)

            msg = make_vesc_rpm_msg(vesc_id, motor_rpm)
            if not self.can_bus.send(msg):
                self.web_ready = False
                self.clear_motion()

            if do_log:
                rows.append(
                    f"{key.upper()} target_w={self.target_rpm[key]:7.1f} "
                    f"cmd_w={wheel_rpm:7.1f} cmd_m={motor_rpm:8.1f}"
                )

        if do_log:
            print(f"[VESC RAMP] hz={CAN_SEND_HZ} deadzone={PS4_DEADZONE:.2f} ramp={RAMP_TIME_S:.2f}s")
            for row in rows:
                print(" ", row)
            print("-" * 72)

            self.last_log = time.time()

    def zero_all(self):
        for vesc_id in VESC_IDS.values():
            msg = make_vesc_rpm_msg(vesc_id, 0.0)
            self.can_bus.send(msg)

    def destroy_node(self):
        print("[VESC] stopping wheels...")
        self.zero_all()
        time.sleep(0.05)
        self.can_bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = VESCMecanumNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        print("\n[VESC] interrupted")

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()