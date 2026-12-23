"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import DT_CTRL

# Lowest set speed of the camera, then of openpilot, in mph and km/h
IMPERIAL_LIMITS = (20, 5)
METRIC_LIMITS = (30, 10)

# ES_Distance->Cruise_Button. The wheel buttons go to the camera, CruiseControl is the car's echo about 50 ms later.
SET, RESUME = 1, -1
BUTTONS = {2: SET, 3: SET, 4: RESUME, 5: RESUME}

# The same steps as the camera: a tap goes to the next multiple of 5, holding the button moves by 1
TAP_STEP = 5
HOLD_FRAMES = round(0.8 / DT_CTRL)
HOLD_REPEAT_FRAMES = round(0.75 / DT_CTRL)

# After engaging with SET the camera still sends its previous set speed for up to 160 ms
CAMERA_SET_FRAMES = round(0.3 / DT_CTRL)


class SetSpeed:
  """
  The set speed for openpilot longitudinal, which can go below the camera's minimum.

  The camera takes over with its own set speed if the comma loses power, so that must never be much higher than the
  one on the dash. openpilot only has its own while the camera's is at its minimum. RES raises the camera's, and then
  that one applies. To go up and stay below the minimum: press the gas, then SET.
  """
  def __init__(self):
    self.target: int | None = None  # None while the camera's set speed applies

    self.enabled_prev = False
    self.button = 0
    self.last_button = 0
    self.button_frames = 0
    self.press_counts = False
    self.tap_counts = False
    self.gas_press = False
    self.camera_min_frames = 0

    self.engage_frames = 0  # left to wait for the camera's new set speed
    self.engage_speed = 0
    self.camera_speed_prev = 0

  def update(self, camera_speed: int, enabled: bool, cruise_button: int, v_ego: float, gas_pressed: bool, is_metric: bool) -> int:
    """All speeds in the units of the dash"""
    camera_min, target_min = METRIC_LIMITS if is_metric else IMPERIAL_LIMITS
    button = BUTTONS.get(cruise_button, 0)
    self.last_button = button or self.last_button
    self.camera_min_frames = self.camera_min_frames + 1 if camera_speed == camera_min else 0
    speed = max(round(v_ego), target_min)

    if camera_speed == 0 and not enabled:  # cruise main was off. It also stays 0 just after engaging for the first time
      self.target = None

    if enabled and not self.enabled_prev and self.last_button == SET:
      # like the camera, start at the current speed. RES goes back to the last set speed.
      stale = speed < camera_min or (self.target is not None and abs(camera_speed - speed) > 1)
      self.engage_frames = CAMERA_SET_FRAMES if stale else 0
      self.engage_speed = speed
      self.target = speed if speed < camera_min else None

    if button != self.button:
      if self.button == SET and not button and enabled and self.press_counts and self.tap_counts and self.button_frames < HOLD_FRAMES:
        if self.gas_press and speed > (camera_min if self.target is None else self.target):
          # like the camera, SET takes the current speed if the driver went faster with the gas
          self.target = speed if speed < camera_min else None
        else:
          self.step_down(TAP_STEP, camera_min, target_min)

      # not the press that engages, and not the tap that brings the camera down to its minimum
      self.press_counts = enabled
      self.tap_counts = self.target is not None or camera_speed == camera_min
      self.gas_press = gas_pressed
      self.button = button
      self.button_frames = 0

    elif button:
      self.button_frames += 1
      held = self.button_frames - HOLD_FRAMES
      # holding SET goes on below the camera's minimum, one step after the camera gets there
      below_camera = self.target is not None or self.camera_min_frames > HOLD_REPEAT_FRAMES // 2
      if button == SET and enabled and self.press_counts and below_camera and held >= 0 and held % HOLD_REPEAT_FRAMES == 0:
        self.step_down(1, camera_min, target_min)

    waiting = enabled and self.engage_frames > 0 and camera_speed == self.camera_speed_prev
    self.engage_frames = self.engage_frames - 1 if waiting else 0
    self.camera_speed_prev = camera_speed
    self.enabled_prev = enabled

    # never below a camera that would go faster on its own
    if camera_speed > camera_min and not waiting:
      self.target = None

    if self.target is not None:
      return self.target
    return self.engage_speed if waiting else camera_speed

  def step_down(self, step: int, camera_min: int, target_min: int):
    speed = camera_min if self.target is None else self.target
    self.target = max((speed - 1) // step * step, target_min)
