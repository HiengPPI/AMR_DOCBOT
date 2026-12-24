#!/usr/bin/env python3

import subprocess
import time
import signal
import sys

import rclpy
from rclpy.node import Node


CAN_CHANNEL = "can1"
CAN_BITRATE = 1000000
CHECK_PERIOD_S = 1.0

SHUTDOWN_CAN_ON_EXIT = True

RESTART_PCAN_SERVICE = False
PCAN_SERVICE_NAME = "pcan-can1.service"


def run_cmd(cmd, timeout=5):
    try:
        result = subprocess.run(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=timeout,
        )
        return result.returncode == 0, result.stdout.strip(), result.stderr.strip()
    except Exception as e:
        return False, "", str(e)


def shutdown_can():
    print(f"[CAN] shutting down {CAN_CHANNEL}...")

    ok, out, err = run_cmd([
        "sudo", "-n",
        "ip", "link", "set", CAN_CHANNEL, "down"
    ], timeout=5)

    if ok:
        print(f"[CAN] {CAN_CHANNEL} is DOWN")
    else:
        print(f"[CAN] failed to shutdown {CAN_CHANNEL}: {err or out}")


class CANManagerNode(Node):
    def __init__(self):
        super().__init__("can_manager_node")

        self.last_setup_try = 0.0
        self.last_ok_print = 0.0
        self.shutdown_done = False

        self.get_logger().info("CAN manager started")
        self.get_logger().info(f"Managing {CAN_CHANNEL} at {CAN_BITRATE} bps")

        self.setup_can(force=True)

        self.timer = self.create_timer(CHECK_PERIOD_S, self.timer_callback)

    def can_status_ok(self):
        ok, out, err = run_cmd(
            ["ip", "-details", "link", "show", CAN_CHANNEL],
            timeout=2
        )

        if not ok:
            return False, f"{CAN_CHANNEL} not found: {err or out}"

        bitrate_ok = f"bitrate {CAN_BITRATE}" in out
        up_ok = "state UP" in out or "<NOARP,UP" in out

        if up_ok and bitrate_ok:
            return True, out

        return False, out

    def setup_can(self, force=False):
        now = time.time()

        if not force and (now - self.last_setup_try < 1.0):
            return

        self.last_setup_try = now

        self.get_logger().warning(
            f"Configuring {CAN_CHANNEL} at {CAN_BITRATE} bps"
        )

        if RESTART_PCAN_SERVICE:
            ok, out, err = run_cmd(
                ["sudo", "-n", "systemctl", "restart", PCAN_SERVICE_NAME],
                timeout=8
            )

            if not ok:
                self.get_logger().warning(
                    f"Failed to restart {PCAN_SERVICE_NAME}: {err or out}"
                )

            time.sleep(0.5)

        ok, out, err = run_cmd(
            ["ip", "link", "show", CAN_CHANNEL],
            timeout=2
        )

        if not ok:
            self.get_logger().warning(
                f"{CAN_CHANNEL} not available yet. Plug CAN-USB in."
            )
            return

        run_cmd([
            "sudo", "-n",
            "ip", "link", "set", CAN_CHANNEL, "down"
        ], timeout=3)

        ok, out, err = run_cmd([
            "sudo", "-n",
            "ip", "link", "set", CAN_CHANNEL,
            "type", "can",
            "bitrate", str(CAN_BITRATE),
            "restart-ms", "100"
        ], timeout=5)

        if not ok:
            self.get_logger().error(
                f"Failed to set CAN bitrate: {err or out}"
            )
            return

        ok, out, err = run_cmd([
            "sudo", "-n",
            "ip", "link", "set", CAN_CHANNEL,
            "txqueuelen", "1000"
        ], timeout=3)

        if not ok:
            self.get_logger().warning(
                f"Failed to set txqueuelen: {err or out}"
            )

        ok, out, err = run_cmd([
            "sudo", "-n",
            "ip", "link", "set", CAN_CHANNEL, "up"
        ], timeout=5)

        if not ok:
            self.get_logger().error(
                f"Failed to bring {CAN_CHANNEL} up: {err or out}"
            )
            return

        self.get_logger().info(f"{CAN_CHANNEL} configured OK")

    def timer_callback(self):
        ok, info = self.can_status_ok()

        if ok:
            now = time.time()

            if now - self.last_ok_print > 5.0:
                #self.get_logger().info(f"{CAN_CHANNEL} OK")
                self.last_ok_print = now

            return

        self.get_logger().warning(f"{CAN_CHANNEL} not OK")
        self.setup_can()

    def shutdown_once(self):
        if self.shutdown_done:
            return

        self.shutdown_done = True
        self.get_logger().info("CAN manager stopping...")

        if SHUTDOWN_CAN_ON_EXIT:
            shutdown_can()


def main(args=None):
    rclpy.init(args=args)
    node = CANManagerNode()

    def signal_handler(sig, frame):
        print("\n[SIGNAL] Ctrl+C received")
        node.shutdown_once()

        if rclpy.ok():
            rclpy.shutdown()

        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        print("\n[KEYBOARD] Ctrl+C")

    finally:
        node.shutdown_once()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()