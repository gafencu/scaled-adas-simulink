#!/usr/bin/env python3
# Forwards /cmd_drive [throttle_us, steering_us] to the Arduino as "throttle,steering\n"; 0.5 s watchdog.

import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import Int32MultiArray

import serial


NEUTRAL_THROTTLE = 1500
NEUTRAL_STEERING = 1500
WATCHDOG_S = 0.5
RESET_DELAY_S = 3.5       # Arduino resets when the port opens
WRITE_MIN_PERIOD_S = 0.0  # >0 rate-limits serial writes


class DriveForwarder(Node):
    def __init__(self):
        super().__init__("pi_drive_forwarder")

        # by-id path: Arduino CH340; ttyUSB numbers can swap with the LiDAR (CP2102)
        self.declare_parameter("port", "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0")
        self.declare_parameter("baud", 115200)
        port = self.get_parameter("port").get_parameter_value().string_value
        baud = self.get_parameter("baud").get_parameter_value().integer_value

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.get_logger().info(f"Opening serial {port} @ {baud} ...")
        self.ser = serial.Serial(port, baud, timeout=0.05)
        time.sleep(RESET_DELAY_S)
        self.get_logger().info("Serial ready.")

        self._lock = threading.Lock()
        self._last_cmd_time = 0.0
        self._last_write_time = 0.0

        self.sub = self.create_subscription(
            Int32MultiArray, "/cmd_drive", self.on_cmd, qos
        )

        self.create_timer(0.02, self.watchdog)

        self.write_cmd(NEUTRAL_THROTTLE, NEUTRAL_STEERING)

    def clamp(self, v):
        return max(1000, min(2000, int(v)))

    def write_cmd(self, throttle, steering):
        throttle = self.clamp(throttle)
        steering = self.clamp(steering)
        line = f"{throttle},{steering}\n".encode("ascii")
        with self._lock:
            now = time.monotonic()
            if WRITE_MIN_PERIOD_S and (now - self._last_write_time) < WRITE_MIN_PERIOD_S:
                return
            try:
                self.ser.write(line)
                self._last_write_time = now
            except serial.SerialException as e:
                self.get_logger().error(f"Serial write failed: {e}")

    def on_cmd(self, msg: Int32MultiArray):
        if len(msg.data) < 2:
            self.get_logger().warn("cmd_drive needs [throttle, steering]; ignoring.")
            return
        throttle, steering = msg.data[0], msg.data[1]
        self._last_cmd_time = time.monotonic()
        self.write_cmd(throttle, steering)

    def watchdog(self):
        if (time.monotonic() - self._last_cmd_time) > WATCHDOG_S:
            self.write_cmd(NEUTRAL_THROTTLE, NEUTRAL_STEERING)

    def shutdown(self):
        try:
            for _ in range(5):
                self.write_cmd(NEUTRAL_THROTTLE, NEUTRAL_STEERING)
                time.sleep(0.02)
            self.ser.close()
        except Exception:
            pass


def main():
    rclpy.init()
    node = DriveForwarder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
