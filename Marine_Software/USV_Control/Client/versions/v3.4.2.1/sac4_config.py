"""Piktronik SAC4 battery-current display calibration (motor CAN BaseID+3).

Default values match the existing C# motor-current calibration (JSerial.cs):
    I[A] = (raw_u16 - 32767) * 0.01875.

Manufacturer SAC CAN manual: current scaling is configurable using controller
parameters CAN CURRENT SCALING A/B (8.12/8.13). The manual's illustrated
factory RMS scale is 1/54.61496 A/count (~0.01831 A/count), so these project
settings MUST be checked against the actually programmed SAC4 / SACTERM values.
This is the controller's estimated battery current, not a shunt measurement.

Override with Windows environment variables if calibration differs:
 set SAC4_BATTERY_A_PER_COUNT=0.01831
 set SAC4_BATTERY_ZERO_RAW=32767
"""
import os

# Invalid Windows environment variables must not stop the COM3 receive thread.
def _read_float(name, default):
    try:
        value = float(os.environ.get(name, str(default)))
        if not (0 < value < 10):
            return default
        return value
    except (TypeError, ValueError, OverflowError):
        return default


def _read_int(name, default):
    try:
        value = int(os.environ.get(name, str(default)))
        if not 0 <= value <= 65534:
            return default
        return value
    except (TypeError, ValueError, OverflowError):
        return default


BATTERY_CURRENT_A_PER_COUNT = _read_float('SAC4_BATTERY_A_PER_COUNT', 0.01875)
BATTERY_CURRENT_ZERO_RAW = _read_int('SAC4_BATTERY_ZERO_RAW', 32767)

