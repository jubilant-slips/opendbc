"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import DT_CTRL

# mph. Only for cars set to mph: the car's minimum in km/h has not been measured
CAR_MIN = 20
SET_SPEED_MIN, SET_SPEED_MAX = 5, 90

# ES_Distance->Cruise_Button. The wheel buttons go to the camera, CruiseControl is the car's echo about 50 ms later.
SET, RESUME = 1, -1
BUTTONS = {2: SET, 3: SET, 4: RESUME, 5: RESUME}

# The same steps as the camera: a tap goes to the next multiple of 5, holding the button moves by 1
TAP_STEP = 5
HOLD_FRAMES = round(0.8 / DT_CTRL)
HOLD_REPEAT_FRAMES = round(0.75 / DT_CTRL)

# After taking the current speed with SET the car still sends its previous set speed for a moment, up to 160 ms on the camera
CAR_SET_FRAMES = round(0.3 / DT_CTRL)

# The camera treats the gas as still pressed for about 1 s after its release. In 38 logged taps of SET, it took the
# current speed up to 0.93 s after the release, and stepped down from 1.29 s.
GAS_RELEASE_FRAMES = round(1. / DT_CTRL)


class SetSpeed:
  """
  The set speed for openpilot longitudinal, which can go below the car's minimum. In km/h it is always the car's.

  An option (LOW_SET_SPEED), only for when the camera is told that cruise is off (EYESIGHT_CRUISE_OFF). The car then counts the button presses that
  openpilot sends it, and the camera follows the car. If the comma loses power, cruise goes on at the car's set speed.

  It is the car's until the driver goes below that minimum. From then on openpilot counts the presses itself, until it
  is back at the minimum. In between, hold_resume asks to keep RES from the car, so that the car stays at its minimum
  and the two are the same again from there up. SET doesn't need that, the car can't go lower.
  """
  def __init__(self):
    self.hold_resume = False  # until the end of the press

    self.target: int | None = None  # None while the car's set speed applies

    self.enabled_prev = False
    self.button = 0
    self.last_button = 0
    self.button_frames = 0
    self.press_counts = False
    self.tap_counts = False
    self.gas_press = False
    self.gas_release_frames = GAS_RELEASE_FRAMES + 1
    self.car_min_frames = 0

    self.engage_frames = 0  # left to wait for the car's new set speed
    self.engage_speed = 0
    self.car_speed_prev = 0

  def update(self, car_speed: int, enabled: bool, cruise_button: int, v_ego: float, gas_pressed: bool, is_metric: bool) -> int:
    """All speeds in the units of the dash"""
    if is_metric:
      self.__init__()
      return car_speed

    button = BUTTONS.get(cruise_button, 0)
    self.last_button = button or self.last_button
    self.car_min_frames = self.car_min_frames + 1 if car_speed == CAR_MIN else 0
    self.gas_release_frames = 0 if gas_pressed else self.gas_release_frames + 1

    speed = min(max(round(v_ego), SET_SPEED_MIN), SET_SPEED_MAX)

    if car_speed == 0 and not enabled:  # cruise main was off. It also stays 0 just after engaging for the first time
      self.target = None

    if enabled and not self.enabled_prev and self.last_button == SET:
      # like the camera, start at the current speed. RES goes back to the last set speed.
      # don't go to the car's previous set speed in between
      stale = self.target is not None and speed >= CAR_MIN and abs(car_speed - speed) > 1
      self.engage_frames = CAR_SET_FRAMES if stale else 0
      self.engage_speed = speed
      self.target = speed if speed < CAR_MIN else None

    if button != self.button:
      if not button and enabled and self.press_counts and self.tap_counts and self.button_frames < HOLD_FRAMES:
        if self.button == SET and self.gas_press and speed > (car_speed if self.target is None else self.target):
          # like the car, SET takes the current speed if the driver went faster with the gas. The car only does that
          # above its own set speed, which can be higher than openpilot's.
          if speed > car_speed:
            self.engage_frames = CAR_SET_FRAMES
            self.engage_speed = speed
            self.target = None
          else:
            self.target = speed
        else:
          self.step(self.button, TAP_STEP)

      # not the press that engages, and not the tap that brings the car down to its minimum
      self.press_counts = enabled
      self.hold_resume = enabled and button == RESUME and self.target is not None and self.target < CAR_MIN
      self.tap_counts = self.target is not None or car_speed == CAR_MIN
      self.gas_press = self.gas_release_frames <= GAS_RELEASE_FRAMES
      self.button = button
      self.button_frames = 0

    elif button:
      self.button_frames += 1
      held = self.button_frames - HOLD_FRAMES
      # holding SET goes on below the car's minimum, one step after the car gets there
      below_car = self.target is not None or self.car_min_frames > HOLD_REPEAT_FRAMES // 2
      if enabled and self.press_counts and below_car and held >= 0 and held % HOLD_REPEAT_FRAMES == 0:
        self.step(button, 1)

    if self.target == car_speed:
      self.target = None

    waiting = enabled and self.target is None and self.engage_frames > 0 and car_speed == self.car_speed_prev
    self.engage_frames = self.engage_frames - 1 if waiting else 0
    self.car_speed_prev = car_speed
    self.enabled_prev = enabled

    if self.target is not None:
      return self.target
    return self.engage_speed if waiting else car_speed

  def step(self, button: int, step: int):
    if self.target is None:
      if button == RESUME:
        return  # the car does this one
      self.target = CAR_MIN

    speed = (self.target - 1) // step * step if button == SET else (self.target // step + 1) * step
    self.target = min(max(speed, SET_SPEED_MIN), SET_SPEED_MAX)
