"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import DT_CTRL, structs

ButtonType = structs.CarState.ButtonEvent.Type

# The camera's lowest set speed and openpilot's, in mph and km/h
IMPERIAL_LIMITS = (20, 5)
METRIC_LIMITS = (30, 10)

# The same steps as the camera: a tap goes to the next multiple of 5, holding the button moves by 1
TAP_STEP = 5
HOLD_FRAMES = round(0.8 / DT_CTRL)
HOLD_REPEAT_FRAMES = round(0.75 / DT_CTRL)


class LowSetSpeed:
  """
  Set speeds below the camera's minimum, for openpilot longitudinal.

  The camera's set speed stays at its minimum and ignores SET there. openpilot counts those presses itself, and the
  presses of RES that bring the speed back up. The camera would raise its own set speed for those, so hide_resume
  tells the controller to keep them from it. From the camera's minimum up, the set speed is the camera's.
  """
  def __init__(self):
    self.target: int | None = None       # below the camera's minimum, None when the camera's set speed applies
    self.hide_resume = False

    self.resume_target: int | None = None
    self.enabled_prev = False
    self.button = None
    self.button_frames = 0
    self.button_counts = False

  def update(self, camera_speed: int, enabled: bool, set_pressed: bool, resume_pressed: bool, gas_pressed: bool, is_metric: bool) -> int:
    camera_min, target_min = METRIC_LIMITS if is_metric else IMPERIAL_LIMITS
    button_prev = self.button

    # The camera has the last word. This also covers it seeing a press that should have been hidden.
    if camera_speed != camera_min:
      self.target = None
      self.resume_target = None

    if enabled and not self.enabled_prev:
      # RES goes back to the last set speed, SET starts at the camera's. Cruise engages while the button is
      # down, usually in the same message.
      self.target = self.resume_target if resume_pressed else None
    elif self.enabled_prev and not enabled:
      self.resume_target = self.target
      self.target = None

    self.update_button(camera_speed == camera_min and enabled and self.enabled_prev, set_pressed, resume_pressed, gas_pressed, camera_min, target_min)
    self.enabled_prev = enabled

    # Never change this during a press: the camera would see a shorter one and act on it
    if ButtonType.resumeCruise not in (self.button, button_prev):
      self.hide_resume = self.target is not None

    return camera_speed if self.target is None else self.target

  def update_button(self, active: bool, set_pressed: bool, resume_pressed: bool, gas_pressed: bool, camera_min: int, target_min: int):
    button = None
    if set_pressed != resume_pressed:
      button = ButtonType.setCruise if set_pressed else ButtonType.resumeCruise

    if button != self.button:
      if button is None and active and self.button_counts and self.button_frames < HOLD_FRAMES:
        self.step(self.button, TAP_STEP, camera_min, target_min)

      # A press counts if it starts here. One that brought the camera down to its minimum, or engaged cruise, doesn't.
      # Neither does SET with the gas pressed, where the driver is going faster than the set speed.
      self.button = button
      self.button_frames = 0
      self.button_counts = active and not (button == ButtonType.setCruise and gas_pressed)

    elif button is not None:
      self.button_frames += 1
      held = self.button_frames - HOLD_FRAMES
      if active and self.button_counts and held >= 0 and held % HOLD_REPEAT_FRAMES == 0:
        self.step(button, 1, camera_min, target_min)

  def step(self, button, step: int, camera_min: int, target_min: int):
    speed = camera_min if self.target is None else self.target
    if button == ButtonType.resumeCruise:
      speed = (speed // step + 1) * step
    else:
      speed = max((speed - 1) // step * step, target_min)

    self.target = speed if speed < camera_min else None
