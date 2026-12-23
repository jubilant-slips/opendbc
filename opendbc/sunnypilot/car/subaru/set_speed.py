"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import DT_CTRL

# mph. Only for cars set to mph: the camera's minimum in km/h has not been measured
CAMERA_MIN = 20
SET_SPEED_MIN, SET_SPEED_MAX = 5, 90

# ES_Distance->Cruise_Button. The wheel buttons go to the camera, CruiseControl is the car's echo about 50 ms later.
SET, RESUME = 1, -1
BUTTONS = {2: SET, 3: SET, 4: RESUME, 5: RESUME}

# The same steps as the camera: a tap goes to the next multiple of 5, holding the button moves by 1
TAP_STEP = 5
HOLD_FRAMES = round(0.8 / DT_CTRL)
HOLD_REPEAT_FRAMES = round(0.75 / DT_CTRL)

# After taking the current speed with SET the camera still sends its previous set speed for up to 160 ms
CAMERA_SET_FRAMES = round(0.3 / DT_CTRL)

# The camera treats the gas as still pressed for about 1 s after its release. In 38 logged taps of SET, it took the
# current speed up to 0.93 s after the release, and stepped down from 1.29 s.
GAS_RELEASE_FRAMES = round(1. / DT_CTRL)


class SetSpeed:
  """
  The set speed for openpilot longitudinal, which can go below the camera's minimum. In km/h it is always the camera's.

  It is the camera's until the driver goes below that minimum. From then on openpilot counts the button presses
  itself, also back above the minimum: the camera counts them too, but from its minimum, so its own set speed ends
  up higher. They are the same again after engaging with SET at the camera's minimum or faster, or after pressing
  SET with the gas pressed, or just released, while driving faster than the camera's set speed.

  With can_hold_resume, camera_speed is the car's own set speed, which follows the presses that openpilot sends it.
  While openpilot's is below the minimum, hold_resume asks to keep RES from the car, so that it stays at the minimum
  and the two are the same again from there up. SET doesn't need that, the car can't go lower.
  """
  def __init__(self, can_hold_resume: bool = False):
    self.can_hold_resume = can_hold_resume
    self.hold_resume = False  # until the end of the press

    self.target: int | None = None  # None while the camera's set speed applies

    self.enabled_prev = False
    self.button = 0
    self.last_button = 0
    self.button_frames = 0
    self.press_counts = False
    self.tap_counts = False
    self.gas_press = False
    self.gas_release_frames = GAS_RELEASE_FRAMES + 1
    self.camera_min_frames = 0

    self.engage_frames = 0  # left to wait for the camera's new set speed
    self.engage_speed = 0
    self.camera_speed_prev = 0

  def update(self, camera_speed: int, enabled: bool, cruise_button: int, v_ego: float, gas_pressed: bool, is_metric: bool) -> int:
    """All speeds in the units of the dash"""
    if is_metric:
      self.__init__(self.can_hold_resume)
      return camera_speed

    button = BUTTONS.get(cruise_button, 0)
    self.last_button = button or self.last_button
    self.camera_min_frames = self.camera_min_frames + 1 if camera_speed == CAMERA_MIN else 0
    self.gas_release_frames = 0 if gas_pressed else self.gas_release_frames + 1

    speed = min(max(round(v_ego), SET_SPEED_MIN), SET_SPEED_MAX)

    if camera_speed == 0 and not enabled:  # cruise main was off. It also stays 0 just after engaging for the first time
      self.target = None

    if enabled and not self.enabled_prev and self.last_button == SET:
      # like the camera, start at the current speed. RES goes back to the last set speed.
      # the camera's previous set speed can be much higher than the one that was in use, so don't go back to it
      stale = self.target is not None and speed >= CAMERA_MIN and abs(camera_speed - speed) > 1
      self.engage_frames = CAMERA_SET_FRAMES if stale else 0
      self.engage_speed = speed
      self.target = speed if speed < CAMERA_MIN else None

    if button != self.button:
      if not button and enabled and self.press_counts and self.tap_counts and self.button_frames < HOLD_FRAMES:
        if self.button == SET and self.gas_press and speed > (camera_speed if self.target is None else self.target):
          # like the camera, SET takes the current speed if the driver went faster with the gas. The camera only does
          # that above its own set speed, which can be higher than openpilot's.
          if speed > camera_speed:
            self.engage_frames = CAMERA_SET_FRAMES
            self.engage_speed = speed
            self.target = None
          else:
            self.target = speed
        else:
          self.step(self.button, TAP_STEP)

      # not the press that engages, and not the tap that brings the camera down to its minimum
      self.press_counts = enabled
      self.hold_resume = self.can_hold_resume and enabled and button == RESUME and self.target is not None and self.target < CAMERA_MIN
      self.tap_counts = self.target is not None or camera_speed == CAMERA_MIN
      self.gas_press = self.gas_release_frames <= GAS_RELEASE_FRAMES
      self.button = button
      self.button_frames = 0

    elif button:
      self.button_frames += 1
      held = self.button_frames - HOLD_FRAMES
      # holding SET goes on below the camera's minimum, one step after the camera gets there
      below_camera = self.target is not None or self.camera_min_frames > HOLD_REPEAT_FRAMES // 2
      if enabled and self.press_counts and below_camera and held >= 0 and held % HOLD_REPEAT_FRAMES == 0:
        self.step(button, 1)

    if self.can_hold_resume and self.target == camera_speed:
      self.target = None

    waiting = enabled and self.target is None and self.engage_frames > 0 and camera_speed == self.camera_speed_prev
    self.engage_frames = self.engage_frames - 1 if waiting else 0
    self.camera_speed_prev = camera_speed
    self.enabled_prev = enabled

    if self.target is not None:
      return self.target
    return self.engage_speed if waiting else camera_speed

  def step(self, button: int, step: int):
    if self.target is None:
      if button == RESUME:
        return  # the camera does this one
      self.target = CAMERA_MIN

    speed = (self.target - 1) // step * step if button == SET else (self.target // step + 1) * step
    self.target = min(max(speed, SET_SPEED_MIN), SET_SPEED_MAX)
