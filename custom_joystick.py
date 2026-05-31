#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 Node: Local Joystick Publisher
-----------------------------------
Reads ADS1115 analog joystick (A0=X, A1=Y) and publishes sx, sy as sensor_msgs/msg/Joy
Topic: /local_joystick
Rate: 10 Hz
"""

import time
import os
from pathlib import Path
import board
import busio
import adafruit_ads1x15.ads1115 as ADS
from adafruit_ads1x15.analog_in import AnalogIn
from collections import deque
import yaml

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

PUBLISH_HZ = 10.0

# ---------- ADC Reader Class ----------
class JoystickReader:
    def __init__(self, logger=None):
        i2c = busio.I2C(board.SCL, board.SDA)
        self.ads = ADS.ADS1115(i2c, address=0x48)
        self.ads.gain = 1
        self.ads.data_rate = 128

        self.x_axis = AnalogIn(self.ads, 0)
        self.y_axis = AnalogIn(self.ads, 1)

        self.calib = {
            "x_min": 3300,
            "x_max": 23700,
            "x_mean": 13500,
            "y_min": 3300,
            "y_max": 23700,
            "y_mean": 13500,
        }
        self._load_robot_calib(logger)
        self.calib_active = True
        self.stable_after = 5.0
        self.last_update = time.time()
        self.mean_init_start = time.time()
        self.mean_init_duration = 2.0
        self.mean_samples_x = []
        self.mean_samples_y = []
        self.mean_locked = False

        self.SMOOTH_N = 5
        self.x_buf, self.y_buf = deque(maxlen=self.SMOOTH_N), deque(maxlen=self.SMOOTH_N)
        self.STEP = 0.05

    def _load_robot_calib(self, logger):
        robot_id = os.getenv("ROBOT_ID", "0")
        cfg_path = Path(__file__).resolve().parent / f"robot_{robot_id}.yaml"
        if not cfg_path.exists():
            if logger:
                logger.warn(
                    f"robot calib file not found: {cfg_path}. Using defaults."
                )
            return
        try:
            with cfg_path.open("r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            for key in ("x_min", "x_max", "x_mean", "y_min", "y_max", "y_mean"):
                if key in data:
                    self.calib[key] = data[key]
            if logger:
                logger.info(
                    f"Loaded joystick calib for ROBOT_ID={robot_id} from {cfg_path}"
                )
        except Exception as e:
            if logger:
                logger.warn(
                    f"Failed to load {cfg_path}: {e}. Using defaults."
                )

    # --- math utils ---
    def normalize_with_mean(self, val, vmin, vmean, vmax, band=0.05):
        if vmax <= vmin:
            return 0.0
        span = vmax - vmin
        if abs(val - vmean) <= band * span:
            return 0.0
        if val < vmean:
            denom = max(1.0, vmean - vmin)
            norm = (val - vmean) / denom
        else:
            denom = max(1.0, vmax - vmean)
            norm = (val - vmean) / denom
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

        if not self.mean_locked:
            if time.time() - self.mean_init_start <= self.mean_init_duration:
                self.mean_samples_x.append(rx)
                self.mean_samples_y.append(ry)
                self.calib["x_mean"] = sum(self.mean_samples_x) / len(self.mean_samples_x)
                self.calib["y_mean"] = sum(self.mean_samples_y) / len(self.mean_samples_y)
                note = "MEAN_INIT"
            else:
                if self.mean_samples_x:
                    self.calib["x_mean"] = sum(self.mean_samples_x) / len(self.mean_samples_x)
                if self.mean_samples_y:
                    self.calib["y_mean"] = sum(self.mean_samples_y) / len(self.mean_samples_y)
                self.mean_locked = True

        # normalize → deadzone → smooth → quantize
        nx = self.apply_deadzone(
            self.normalize_with_mean(
                rx, self.calib["x_min"], self.calib["x_mean"], self.calib["x_max"]
            )
        )
        ny = self.apply_deadzone(
            self.normalize_with_mean(
                ry, self.calib["y_min"], self.calib["y_mean"], self.calib["y_max"]
            )
        )
        sx = self.quantize(self.smooth_update(self.x_buf, nx))
        sy = -1.0 * self.quantize(self.smooth_update(self.y_buf, ny))  # invert Y

        return sx, sy, note, rx, ry

# ---------- ROS2 Node ----------
class LocalJoystickNode(Node):
    def __init__(self):
        super().__init__("local_joystick")
        self.joy_pub = self.create_publisher(Joy, "local_joystick", 10)
        self.reader = JoystickReader(self.get_logger())
        self.timer = self.create_timer(1.0 / PUBLISH_HZ, self.timer_callback)
        self.get_logger().info("✅ Local Joystick Node started (publishing /local_joystick)")

    def timer_callback(self):
        sx, sy, note, rx, ry = self.reader.read()
        if max(abs(sx), abs(sy)) < 0.1:
            return
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = [sx, -1*sy]
        msg.buttons = []
        self.joy_pub.publish(msg)

        # Debug print
        self.get_logger().info(
            f"raw_x={rx}, raw_y={ry}, sx={sx:+.2f}, sy={sy:+.2f}, {note}"
        )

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
