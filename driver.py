#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ADS1115 Joystick Reader (A0 = X, A2 = Y)
----------------------------------------
Features:
- Reads raw ADC values at 20 Hz
- Auto-calibrates min/max per axis (expands as you move)
- Normalizes to [-1, +1]
- Applies ±0.05 dead zone
- Smooths using moving average (N = 5)
- Quantizes output to 0.05 steps for stability
- Displays timestamp, raw values, normalized + filtered outputs
"""

import time
import board
import busio
import adafruit_ads1x15.ads1115 as ADS
from adafruit_ads1x15.analog_in import AnalogIn
from collections import deque

# ---------- I2C & ADC Setup ----------
i2c = busio.I2C(board.SCL, board.SDA)
ads = ADS.ADS1115(i2c, address=0x48)
ads.gain = 1
ads.data_rate = 128

# ---------- Channels ----------
x_axis = AnalogIn(ads, 0)  # A0 → X
y_axis = AnalogIn(ads, 1)  # A1 → Y

# ---------- Calibration defaults (based on observed range) ----------
calib = {
    "x_min": 3300,
    "x_max": 23700,
    "y_min": 3300,
    "y_max": 23700,
}
calib_active = True
stable_after = 5.0   # seconds before locking calibration
last_update = time.time()

# ---------- Moving-average smoothing ----------
SMOOTH_N = 5
x_buf, y_buf = deque(maxlen=SMOOTH_N), deque(maxlen=SMOOTH_N)

# ---------- Quantization Step ----------
STEP = 0.05  # joystick output resolution (−1 → +1 in 0.05 increments)

def normalize(val, vmin, vmax):
    """Map [vmin, vmax] → [-1, +1], clamped."""
    if vmax <= vmin:
        return 0.0
    norm = 2 * (val - vmin) / (vmax - vmin) - 1
    return max(-1.0, min(1.0, norm))

def apply_deadzone(val, dz=0.05):
    """Zero small values within ±deadzone."""
    return 0.0 if abs(val) < dz else val

def smooth_update(buf, new_val):
    """Update moving average buffer and return smoothed value."""
    buf.append(new_val)
    return sum(buf) / len(buf)

def quantize(val, step=STEP):
    """Snap value to discrete step size (e.g., 0.05)."""
    return round(val / step) * step

print("timestamp(s), x_raw, y_raw, x_norm, y_norm, x_smooth, y_smooth, note")
print("--------------------------------------------------------------------------")

# ---------- Main Loop ----------
while True:
    t = time.time()
    rx, ry = x_axis.value, y_axis.value
    note = ""

    # --- Auto-calibration expansion ---
    if calib_active:
        updated = False
        if rx < calib["x_min"]:
            calib["x_min"] = rx; updated = True
        if rx > calib["x_max"]:
            calib["x_max"] = rx; updated = True
        if ry < calib["y_min"]:
            calib["y_min"] = ry; updated = True
        if ry > calib["y_max"]:
            calib["y_max"] = ry; updated = True

        if updated:
            last_update = t
            note = "CALIBRATING"

        # Stop calibrating after stable period
        if t - last_update > stable_after:
            calib_active = False
            note = "LOCKED"

    # --- Normalize + dead-zone ---
    nx = apply_deadzone(normalize(rx, calib["x_min"], calib["x_max"]))
    ny = apply_deadzone(normalize(ry, calib["y_min"], calib["y_max"]))

    # --- Smooth + quantize ---
    sx = quantize(smooth_update(x_buf, nx))
    sy = -1.0 * quantize(smooth_update(y_buf, ny))

    print(f"{t:.3f}, {rx:6d}, {ry:6d}, {nx:+.3f}, {ny:+.3f}, {sx:+.2f}, {sy:+.2f}, {note}")
    time.sleep(0.05)  # 20 Hz

