import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.longitudinal import LONG_TUNE
from opendbc.car.subaru.values import CAR, DBC
from opendbc.sunnypilot.car.subaru.low_set_speed import LowSetSpeed

TAP, HOLD = 6, 82  # frames, a short press and one just long enough for the first 1 mph step

ENGAGE_DELAYS = (0, 2, 4)  # from the press to cruise engaging, logged from a 2019 Outback: 0 or 20 ms


class Camera:
  """The camera's set speed, following the buttons it can see"""
  def __init__(self, speed, minimum):
    self.speed = speed
    self.minimum = minimum
    self.button = 0
    self.frames = 0
    self.counts = False
    self.enabled_prev = False

  def update(self, enabled, button):
    self.counts &= enabled
    if button != self.button:
      if button == 0 and self.counts and self.frames < 80:
        self.speed = (self.speed // 5 + 1) * 5 if self.button > 0 else max((self.speed - 1) // 5 * 5, self.minimum)
      self.button, self.frames, self.counts = button, 0, enabled and self.enabled_prev  # the press that engages cruise doesn't count
    elif button:
      self.frames += 1
      if self.counts and self.frames >= 80 and (self.frames - 80) % 75 == 0:
        self.speed = max(self.speed + button, self.minimum)
    self.enabled_prev = enabled


class TestLowSetSpeed(unittest.TestCase):
  def setUp(self):
    self._reset()

  def _reset(self, camera_speed=20, metric=False, hiding=True):
    self.low = LowSetSpeed()
    self.metric = metric
    self.hiding = hiding  # whether hiding the button from the camera works
    self.camera = Camera(camera_speed, 30 if metric else 20)
    self.enabled = True
    self.gas = False
    self._run(0, 10)

  def _run(self, button, frames):
    for _ in range(frames):
      self.speed = self.low.update(self.camera.speed, self.enabled, button < 0, button > 0, self.gas, self.metric)
      hidden = self.hiding and button > 0 and self.low.hide_resume
      self.camera.update(self.enabled, 0 if hidden else button)
    return self.speed

  def _press(self, button, frames=TAP):
    self._run(button, frames)
    return self._run(0, 20)

  def _set(self, frames=TAP):
    return self._press(-1, frames)

  def _resume(self, frames=TAP):
    return self._press(1, frames)

  def test_taps(self):
    self.assertEqual([15, 10, 5, 5], [self._set() for _ in range(4)])
    self.assertEqual(20, self.camera.speed)
    self.assertEqual([10, 15, 20], [self._resume() for _ in range(3)])
    # no jump on the way out: the camera is still at its minimum
    self.assertEqual(20, self.camera.speed)
    self.assertEqual([25, 30, 25, 20, 15], [self._resume(), self._resume(), self._set(), self._set(), self._set()])

  def test_hold(self):
    self.assertEqual(19, self._set(HOLD))
    self.assertEqual(17, self._set(HOLD + 75))
    self.assertEqual(18, self._resume(HOLD))
    self.assertEqual(20, self._resume())  # a tap goes to the next multiple of 5
    self.assertEqual(5, self._set(2000))

  def test_hold_up_to_the_camera_minimum(self):
    # letting go at any time after reaching it must not look like a tap to the camera
    for extra in range(0, 300, 7):
      self._reset()
      self._set(HOLD)
      self.assertEqual(20, self._resume(HOLD + extra), extra)
      self.assertEqual(20, self.camera.speed, extra)
      self.assertEqual(25, self._resume())

  def test_hold_down_to_the_camera_minimum(self):
    # needs a new press to go lower
    self._reset(camera_speed=22)
    self.assertEqual(20, self._set(1000))
    self.assertEqual(15, self._set())

  def test_above_camera_minimum(self):
    # always the camera's set speed, and it sees every button
    for speed in range(21, 90):
      self._reset(camera_speed=speed)
      for button, frames in ((1, TAP), (-1, TAP), (1, HOLD), (0, 5)):
        self._run(button, frames)
        self.assertFalse(self.low.hide_resume)
        self._run(0, 20)
        self.assertEqual(self.camera.speed, self.speed)

  def test_engage(self):
    # SET engages at the camera's set speed, that press doesn't lower it
    for delay in ENGAGE_DELAYS:
      self._reset()
      self._disengage()
      self.assertEqual(20, self._engage(-1, delay))
      self.assertEqual(15, self._set())

  def _disengage(self):
    self.enabled = False
    self.assertEqual(20, self._run(0, 50))
    self.assertFalse(self.low.hide_resume)  # RES has to reach the camera to engage

  def _engage(self, button, delay=0):
    self._run(button, delay)
    self.assertFalse(self.low.hide_resume)
    self.enabled = True
    self._run(button, 3)
    return self._run(0, 20)

  def test_resume(self):
    for delay in ENGAGE_DELAYS:
      self._reset()
      self._set()
      self._disengage()
      self.assertEqual(15, self._engage(1, delay))
      self.assertEqual(20, self._resume())
      self.assertEqual(20, self.camera.speed)
    # SET starts over, also after an earlier RES that didn't engage
    self._set()
    self._disengage()
    self._resume()
    self.assertEqual(20, self._engage(-1))
    self._disengage()
    self.assertEqual(20, self._engage(1))

  def test_no_resume_after_camera_change(self):
    # cruise main switched off, or a new set speed
    for camera_speed in (0, 35):
      self._reset()
      self._set()
      self._disengage()
      self.camera.speed = camera_speed
      self._run(0, 5)
      self.camera.speed = 20
      self.assertEqual(20, self._engage(1))

  def test_disengage_during_press(self):
    for button in (-1, 1):
      self._reset()
      self._set()
      self._run(button, 3)
      self.enabled = False
      self._run(button, 200)
      self.assertEqual(20, self._run(0, 20))
      self.assertFalse(self.low.hide_resume)

  def test_set_with_gas(self):
    self.gas = True
    self.assertEqual(20, self._set())
    self.assertEqual(20, self._set(HOLD))
    self.gas = False
    self.assertEqual(15, self._set())
    self.gas = True
    self.assertEqual(15, self._set())
    self.assertEqual(20, self._resume())

  def test_camera_sees_the_press_anyway(self):
    # then it's the camera's set speed, never one that differs from the dash
    self._reset(hiding=False)
    self.assertEqual(10, [self._set() for _ in range(2)][-1])
    self.assertEqual(25, self._resume())
    self.assertEqual(25, self.camera.speed)

  def test_metric(self):
    self._reset(camera_speed=30, metric=True)
    self.assertEqual([25, 20, 15, 10, 10], [self._set() for _ in range(5)])
    self.assertEqual([15, 20, 25, 30, 35], [self._resume() for _ in range(5)])


class TestLowSetSpeedCar(unittest.TestCase):
  CAR = CAR.SUBARU_OUTBACK_PREGLOBAL_2018

  def _interface(self, alpha_long=True):
    fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.engine, fwVersion=LONG_TUNE[self.CAR][0].engine_fw[0])]
    CI = interfaces[self.CAR]
    CP = CI.get_params(self.CAR, gen_empty_fingerprint(), fw, alpha_long=alpha_long, is_release=False, docs=False)
    CP_SP = CI.get_params_sp(CP, self.CAR, gen_empty_fingerprint(), fw, alpha_long=alpha_long, is_release_sp=False, docs=False)
    car = CI(CP, CP_SP)
    self._update(car, 0)  # the parser adds messages on first read
    return car

  def _update(self, CI, frame, button=None, camera_speed=20, imperial=1):
    cruise = {"Cruise_On": 1, "Cruise_Activated": 1, "Signal5": 0xABCD, "Signal6": 0x1234, "Signal8": 0x5A5}
    if button is not None:
      cruise[button] = 1
    msgs = (("CruiseControl", 0, cruise), ("Dash_State2", 0, {"UNITS": imperial}), ("ES_DashStatus", 2, {"Cruise_Set_Speed": camera_speed}))
    return CI.update([(frame * 20_000_000, [CanData(*self.packer.make_can_msg(*msg)) for msg in msgs])])[0]

  def setUp(self):
    self.packer = CANPacker(DBC[self.CAR][Bus.pt])

  def _tap(self, CI, button):
    speeds, copies = [], []
    CC = structs.CarControl(enabled=True, longActive=True).as_reader()
    for frame in range(10):
      speeds.append(self._update(CI, frame + 1, button if 2 <= frame < 5 else None).cruiseState.speed)
      for _ in range(2):  # each copy only once
        copies += [dat for addr, dat, bus in CI.apply(CC, structs.CarControlSP(), 0)[1] if (addr, bus) == (0x144, 2)]
    self.assertEqual(10, len(copies))
    self.assertTrue(all(int.from_bytes(dat, "little").bit_count() % 2 for dat in copies))
    self.assertTrue(all(dat[2:] == bytes.fromhex("cdab3412535a") for dat in copies), copies)
    return speeds[-1] * CV.MS_TO_MPH, [dat[0] >> 3 & 0b11 for dat in copies]

  def test_buttons_and_copies(self):
    CI = self._interface()
    pressed = [0, 0, 1, 1, 1, 0, 0, 0, 0, 0]
    # the camera sees RES until there is a low set speed
    speed, buttons = self._tap(CI, "RES_BUTTON")
    self.assertAlmostEqual(20, speed, places=4)
    self.assertEqual([2 * p for p in pressed], buttons)
    speed, buttons = self._tap(CI, "SET_BUTTON")
    self.assertAlmostEqual(15, speed, places=4)
    self.assertEqual(pressed, buttons)
    speed, buttons = self._tap(CI, "RES_BUTTON")
    self.assertAlmostEqual(20, speed, places=4)
    self.assertEqual([0] * 10, buttons)

  def test_units(self):
    for imperial, unit in ((0, CV.KPH_TO_MS), (1, CV.MPH_TO_MS)):
      self.assertAlmostEqual(45 * unit, self._update(self._interface(), 1, camera_speed=45, imperial=imperial).cruiseState.speed, places=4)

  def test_only_with_openpilot_longitudinal(self):
    CI = self._interface(alpha_long=False)
    for frame, button in enumerate((None, None, "SET_BUTTON", "SET_BUTTON", None, None)):
      ret = self._update(CI, frame + 1, button)
    self.assertAlmostEqual(20 * CV.MPH_TO_MS, ret.cruiseState.speed, places=4)


if __name__ == "__main__":
  unittest.main()
