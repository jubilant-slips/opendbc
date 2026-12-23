"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag


class SubaruSafetyFlagsSP:
  STOP_AND_GO = 1
  EYESIGHT_CRUISE_OFF = 2
  EYESIGHT_SEATBELT_OFF = 4


class SubaruFlagsSP(IntFlag):
  STOP_AND_GO = 1
  STOP_AND_GO_MANUAL_PARKING_BRAKE = 2
  EYESIGHT_CRUISE_OFF = 4  # with openpilot longitudinal, the camera is told that cruise is off
  EYESIGHT_SEATBELT_OFF = 8  # and, while cruise is on, that the driver's seat belt is unbuckled
