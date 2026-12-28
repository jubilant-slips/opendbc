"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag


class SubaruSafetyFlagsSP:
  STOP_AND_GO = 1
  EYESIGHT_CRUISE_OFF = 2
  LOW_SPEED_TORQUE = 4


class SubaruFlagsSP(IntFlag):
  STOP_AND_GO = 1
  STOP_AND_GO_MANUAL_PARKING_BRAKE = 2
  EYESIGHT_CRUISE_OFF = 4  # with openpilot longitudinal, the camera is told that cruise is off
  LOW_SET_SPEED = 8  # with EYESIGHT_CRUISE_OFF, openpilot's set speed can go below the car's minimum
  LOW_SPEED_TORQUE = 16  # more steering torque below 13 m/s


# Highest steering torque by speed in m/s with LOW_SPEED_TORQUE. Must match subaru_preglobal.h
# Measured on a 2019 Outback: at 20 mph, 2243 corners as hard as 2047 does from 23 to 40 mph. At 15 mph, that would take about 2650,
# but the steering stops following LKAS until a restart if the command passes about 2500
LOW_SPEED_TORQUE_STEER_MAX_LOOKUP = ([6.7, 13.], [2350, 2047])
