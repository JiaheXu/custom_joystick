#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Read real-time joystick X/Y analog values from ADS1115 (A0 → X, A2 → Y)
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
ads.gain = 1          # ±4.096 V range
ads.data_rate = 128   # internal sample rate

# Define joystick channels
x_axis = AnalogIn(ads, 0)  # A0 → X
y_axis = AnalogIn(ads, 1)  # A2 → Y

print("timestamp(s), x_raw, x_volt(V), y_raw, y_volt(V)")
print("---------------------------------------------------")

# 20 Hz = every 0.05 s
while True:
    t = time.time()
    print(f"{t:.3f}, {x_axis.value:6d}, {x_axis.voltage:7.5f}, {y_axis.value:6d}, {y_axis.voltage:7.5f}")
    time.sleep(0.05)

