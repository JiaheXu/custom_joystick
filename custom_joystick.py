#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 Node: Local Joystick Publisher
-----------------------------------
Reads ADS1115 analog joystick (A0=X, A1=Y) and publishes sx, sy as sensor_msgs/msg/Joy
Topic: /local_joystick
Rate: 20 Hz
"""

import time
import board
import busio
import adafruit_ads1x15.ads1115 as ADS
from adafruit_ads1x15.analog_in import AnalogIn
from collections import deque

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

# ---------- ADC Reader Class ----------
class JoystickReader:
    def __init__(self):
        i2c = busio.I2C(board.SCL, board.SDA)
        self.ads = ADS.ADS1115(i2c, address=0x48)
        self.ads.gain = 1
        self.ads.data_rate = 128

        self.x_axis = AnalogIn(self.ads, 0)
        self.y_axis = AnalogIn(self.ads, 1)

        self.calib = {
            "x_min": 3300,
            "x_max": 23700,
            "y_min": 3300,
            "y_max": 23700,
        }
        self.calib_active = True
        self.stable_after = 5.0
        self.last_update = time.time()

        self.SMOOTH_N = 5
        self.x_buf, self.y_buf = deque(maxlen=self.SMOOTH_N), deque(maxlen=self.SMOOTH_N)
        self.STEP = 0.05

    # --- math utils ---
    def normalize(self, val, vmin, vmax):
        if vmax <= vmin:
            return 0.0
        norm = 2 * (val - vmin) / (vmax - vmin) - 1
        return max(-1.0, min(1.0, norm))

    def apply_deadzone(self, val, dz=0.05):
        return 0.0 if abs(val) < dz else val

    def smooth_update(self, buf, new_val):
        buf.append(new_val)
        return sum(buf) / len(buf)

    def quantize(self, val):
        return round(val / self.STEP) * self.STEP

    # --- main reading function ---
    def read(self):
        rx, ry = self.x_axis.value, self.y_axis.value
        note = ""

        # auto-calibration expansion
        if self.calib_active:
            updated = False
            if rx < self.calib["x_min"]:
                self.calib["x_min"] = rx; updated = True
            if rx > self.calib["x_max"]:
                self.calib["x_max"] = rx; updated = True
            if ry < self.calib["y_min"]:
                self.calib["y_min"] = ry; updated = True
            if ry > self.calib["y_max"]:
                self.calib["y_max"] = ry; updated = True

            if updated:
                self.last_update = time.time()
                note = "CALIBRATING"

            if time.time() - self.last_update > self.stable_after:
                self.calib_active = False
                note = "LOCKED"

        # normalize → deadzone → smooth → quantize
        nx = self.apply_deadzone(self.normalize(rx, self.calib["x_min"], self.calib["x_max"]))
        ny = self.apply_deadzone(self.normalize(ry, self.calib["y_min"], self.calib["y_max"]))
        sx = self.quantize(self.smooth_update(self.x_buf, nx))
        sy = -1.0 * self.quantize(self.smooth_update(self.y_buf, ny))  # invert Y

        return sx, sy, note

# ---------- ROS2 Node ----------
class LocalJoystickNode(Node):
    def __init__(self):
        super().__init__("local_joystick")
        self.publisher_ = self.create_publisher(Joy, "local_joystick", 10)
        self.reader = JoystickReader()
        self.timer = self.create_timer(0.05, self.timer_callback)  # 20 Hz
        self.get_logger().info("✅ Local Joystick Node started (publishing /local_joystick)")

    def timer_callback(self):
        sx, sy, note = self.reader.read()
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = [sx, sy]
        msg.buttons = []
        self.publisher_.publish(msg)

        # Debug print
        self.get_logger().info(f"sx={sx:+.2f}, sy={sy:+.2f}, {note}")

# ---------- Main ----------
def main(args=None):
    rclpy.init(args=args)
    node = LocalJoystickNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("👋 Joystick node stopped.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()

