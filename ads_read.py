#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Read joystick (ADS1115 A0=X, A2=Y)
Outputs both raw voltage and normalized [-1, 1] values
Sampling rate: 20 Hz
"""

import time
import board
import busio
import adafruit_ads1x15.ads1115 as ADS
from adafruit_ads1x15.analog_in import AnalogIn

# Initialize I2C
i2c = busio.I2C(board.SCL, board.SDA)

# Initialize ADS1115
ads = ADS.ADS1115(i2c, address=0x48)
ads.gain = 1
ads.data_rate = 128

# Joystick channels
x_axis = AnalogIn(ads, 0)  # A0 → X
y_axis = AnalogIn(ads, 1)  # A2 → Y

# Calibrated voltage range (adjust if needed)
V_MIN = 3260
V_MAX = 23900

# 13190
def normalize(v, vmin=V_MIN, vmax=V_MAX):
    """Map voltage [vmin, vmax] to [-1, 1]"""
    norm = 2 * (v - vmin) / (vmax - vmin) - 1
    # Clamp to safe range
    return max(-1.0, min(1.0, norm))

print("timestamp(s), x_volt(V), y_volt(V), x_norm, y_norm")
print("----------------------------------------------------")

while True:
    t = time.time()
    val_x, val_y = x_axis.value, y_axis.value
    nx, ny = normalize(vx), normalize(vy)
    print(f"{t:.3f}, {vx:7.4f}, {vy:7.4f}, {nx:+.3f}, {ny:+.3f}")
    time.sleep(0.05)  # 20 Hz

