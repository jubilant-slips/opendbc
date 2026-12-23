import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.longitudinal import LONG_TUNE
from opendbc.car.subaru.values import CAR, DBC
from opendbc.sunnypilot.car.subaru.set_speed import SetSpeed

SET, RES = 2, 4  # Cruise_Button
TAP, HOLD = 6, 82  # frames, a short press and one just long enough for the first 1 mph step


class Car:
  """The camera, which gets the buttons first, and the car's cruise state that follows about 50 ms later"""
  def __init__(self, camera_speed, enabled, v_ego, metric):
    self.minimum = 30 if metric else 20
    self.camera_speed = camera_speed
    self.enabled = enabled
    self.v_ego = v_ego
    self.gas = False
    self.button = 0
    self.frames = 0
    self.engages = False
    self.history = [enabled] * 5
    self.speeds = [camera_speed] * 15

  @property
  def reported_speed(self):
    # up to 140 ms late
    return self.speeds[0]

  def update(self, button):
    if button != self.button:
      if button == 0 and not self.engages and self.frames < 80:
        if self.button == SET and self.gas and self.v_ego > self.camera_speed:
          self.camera_speed = round(self.v_ego)
        else:
          self.step(5)
      if button:
        self.engages = not self.enabled
        if self.engages and (button == SET or not self.camera_speed):
          self.camera_speed = max(round(self.v_ego), self.minimum)
        self.enabled = True
      self.button, self.frames = button, 0
    elif button:
      self.frames += 1
      if not self.engages and self.frames >= 80 and (self.frames - 80) % 75 == 0:
        self.step(1)
    self.history = [*self.history[1:], self.enabled]
    self.speeds = [*self.speeds[1:], self.camera_speed]

  def step(self, step):
    up = self.button == RES
    self.camera_speed = max((self.camera_speed // step + 1) * step if up else (self.camera_speed - 1) // step * step, self.minimum)

  def disengage(self):
    self.enabled = False
    self.history = [False] * 5


class TestSetSpeed(unittest.TestCase):
  def setUp(self):
    self._reset()

  def _reset(self, camera_speed=20, enabled=True, v_ego=20., metric=False):
    self.set_speed = SetSpeed()
    self.metric = metric
    self.settled_frames = 0
    self.car = Car(camera_speed, enabled, v_ego, metric)
    self._run(0, 20)

  def _run(self, button, frames):
    for _ in range(frames):
      self.car.update(button)
      self.speed = self.set_speed.update(self.car.reported_speed, self.car.history[0], button, self.car.v_ego, self.car.gas, self.metric)
      self._check_camera()
    return self.speed

  def _check_camera(self):
    # what the camera would do on its own if the comma loses power: the set speed on the dash, or its minimum.
    # Not for the 300 ms it can take to report a new one.
    settled = len(set(self.car.speeds)) == 1 and len(set(self.car.history)) == 1
    self.settled_frames = self.settled_frames + 1 if settled else 0
    if self.settled_frames > 30 and self.car.enabled:
      self.assertEqual(max(self.speed, self.car.minimum), self.car.camera_speed)

  def _press(self, button, frames=TAP):
    self._run(button, frames)
    return self._run(0, 20)

  def _taps(self, button, n):
    return [self._press(button) for _ in range(n)]

  def _disengage(self):
    self.car.disengage()
    return self._run(0, 50)

  def test_steps(self):
    self._reset(camera_speed=35)
    self.assertEqual([30, 25, 20, 15, 10, 5, 5], self._taps(SET, 7))
    # RES goes back to the camera's
    self.assertEqual([25, 30, 35], self._taps(RES, 3))
    self.assertEqual([30, 25, 20, 15, 10, 5], self._taps(SET, 6))

  def test_resume_always_goes_to_the_camera(self):
    for taps in range(1, 5):
      for frames, expected in ((TAP, 25), (HOLD, 21), (HOLD + 75, 22)):
        self._reset()
        self._taps(SET, taps)
        self.assertEqual(expected, self._press(RES, frames))
        self.assertEqual(expected, self.car.camera_speed)
        self.assertIsNone(self.set_speed.target)

  def test_gas_and_set(self):
    self._taps(SET, 3)
    self.car.gas = True
    for v_ego, expected in ((8., 8), (15.2, 15), (15.2, 10), (3., 5), (19.4, 19), (19.6, 20), (27., 27)):
      self.car.v_ego = v_ego
      self.assertEqual(expected, self._press(SET), v_ego)
      self.assertEqual(max(expected, 20), self.car.camera_speed)
    # only with the gas: the car is also faster than the set speed while it slows down
    self._reset()
    self.car.v_ego = 18.
    self.assertEqual([15, 10], self._taps(SET, 2))

  def test_engage_at_current_speed(self):
    for v_ego, expected in ((0., 5), (3., 5), (6.6, 7), (15., 15), (15.4, 15), (19.4, 19), (19.6, 20), (20., 20), (33., 33)):
      for frames in (4, TAP, 16):  # cruise is reported after the shortest taps have ended
        for camera_speed in (0, 20, 45):
          self._reset(camera_speed, enabled=False, v_ego=v_ego)
          self.assertEqual(expected, self._press(SET, frames), (v_ego, frames))
          self.assertEqual((max(expected, 20) // 5 + 1) * 5, self._press(RES))

  def test_resume(self):
    for frames in (4, TAP, 16):
      self._reset()
      self._taps(SET, 2)
      self.assertEqual(10, self._disengage())
      self.assertEqual(10, self._press(RES, frames))
      # the last button before was SET
      self._press(SET)
      self._disengage()
      self.assertEqual(5, self._press(RES, frames))
      # SET starts at the current speed again
      self._disengage()
      self.car.v_ego = 12.
      self.assertEqual(12, self._press(SET, frames))

  def test_resume_from_camera_minimum(self):
    # still the camera's
    self.assertEqual([25, 30], self._taps(RES, 2))
    self.assertIsNone(self.set_speed.target)

  def test_no_jump_when_engaging_above_the_camera_minimum(self):
    # the camera sends its previous set speed for a moment
    for v_ego in (20., 22., 33., 50.):
      for frames in (4, TAP, 16):
        self._reset()
        self._taps(SET, 2)
        self._disengage()
        self.car.v_ego = v_ego
        speeds = [self._run(SET, 1) for _ in range(frames)] + [self._run(0, 1) for _ in range(60)]
        changes = [speed for i, speed in enumerate(speeds) if i == 0 or speed != speeds[i - 1]]
        self.assertEqual([10, round(v_ego)], changes)

  def test_camera_keeps_its_set_speed_when_engaging(self):
    # the camera has the last word, also if it doesn't take the current speed
    for v_ego, camera_speed in ((12., 35), (25., 20)):
      set_speed = SetSpeed()
      set_speed.update(camera_speed, False, SET, v_ego, False, False)
      set_speed.target = 10 if camera_speed == 20 else None
      for i in range(60):
        speed = set_speed.update(camera_speed, True, SET if i < TAP else 0, v_ego, False, False)
        self.assertEqual(v_ego if i < 30 else camera_speed, speed)
      self.assertIsNone(set_speed.target)

  def test_main_off(self):
    self._press(SET)
    self._disengage()
    self.car.camera_speed = 0
    self.assertEqual(0, self._run(0, 20))
    self.car.v_ego = 30.
    self.assertEqual(30, self._press(RES))

  def test_hold(self):
    self.assertEqual(19, self._press(SET, HOLD))
    self.assertEqual(17, self._press(SET, HOLD + 75))
    self.assertEqual(15, self._press(SET))  # a tap goes to the next multiple of 5
    self.assertEqual(5, self._press(SET, 2000))
    self.assertEqual(23, self._press(RES, HOLD + 2 * 75))
    # on through the camera's minimum
    self.assertEqual(17, self._press(SET, HOLD + 5 * 75))

  def test_hold_down_from_the_camera(self):
    for camera_delay in (0, 5, 10):
      self._reset(camera_speed=22)
      speeds = []
      cameras = [22] * (camera_delay + 1)
      for _ in range(HOLD + 5 * 75):
        self.car.update(SET)
        cameras = [*cameras[1:], self.car.camera_speed]
        speeds.append(self.set_speed.update(cameras[0], True, SET, 20., False, False))
      self.assertEqual([22, 21, 20, 19, 18, 17, 16], sorted(set(speeds), reverse=True)[:7])
      self.assertEqual(speeds, sorted(speeds, reverse=True))
      self.assertGreaterEqual(min(speeds.count(s) for s in (21, 20, 19)), 75 - camera_delay)

  def test_above_camera_minimum(self):
    # always the camera's set speed
    for speed in range(21, 80):
      self._reset(camera_speed=speed)
      for button, frames in ((RES, TAP), (SET, TAP), (RES, HOLD), (RES, 300)):
        self._press(button, frames)
        self.assertEqual(self.car.camera_speed, self.speed)
        self.assertIsNone(self.set_speed.target)

  def test_disengage_during_press(self):
    for button in (SET, RES):
      for frames in (3, 200):
        self._reset()
        self._press(SET)
        self._run(button, 3)
        self.car.disengage()
        self._run(button, frames)
        self._run(0, 20)
        # if the camera still counts RES, its set speed applies
        self.assertEqual(15 if button == SET else self.car.camera_speed, self.speed)

  def test_other_buttons(self):
    self._press(SET)
    for button in (1, 6, 7):
      self.assertEqual(15, self._press(button))

  def test_metric(self):
    self._reset(camera_speed=35, metric=True)
    self.assertEqual([30, 25, 20, 15, 10, 10], self._taps(SET, 6))
    self.assertEqual([35, 40], self._taps(RES, 2))


class TestSetSpeedCar(unittest.TestCase):
  CAR = CAR.SUBARU_OUTBACK_PREGLOBAL_2018

  def setUp(self):
    self.packer = CANPacker(DBC[self.CAR][Bus.pt])
    self.camera_speed = 20

  def _interface(self, alpha_long=True):
    fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.engine, fwVersion=LONG_TUNE[self.CAR][0].engine_fw[0])]
    CI = interfaces[self.CAR]
    CP = CI.get_params(self.CAR, gen_empty_fingerprint(), fw, alpha_long=alpha_long, is_release=False, docs=False)
    CP_SP = CI.get_params_sp(CP, self.CAR, gen_empty_fingerprint(), fw, alpha_long=alpha_long, is_release_sp=False, docs=False)
    car = CI(CP, CP_SP)
    self.frame = 0
    self._update(car)  # the parser adds messages on first read
    return car

  def _update(self, car, button=0, camera_speed=20, imperial=1):
    msgs = [("CruiseControl", 0, {"Cruise_On": 1, "Cruise_Activated": 1}), ("Dash_State2", 0, {"UNITS": imperial}),
            ("ES_Distance", 2, {"Cruise_Button": button})]
    if self.frame % 2 == 0:
      msgs.append(("ES_DashStatus", 2, {"Cruise_Set_Speed": camera_speed, "COUNTER": self.frame // 2 % 8, "Signal8": 0x5A5}))
    self.frame += 1
    return car.update([(self.frame * 20_000_000, [CanData(*self.packer.make_can_msg(*msg)) for msg in msgs])])[0]

  def _run(self, car, button=0, camera_speed=20):
    """Returns the set speed and the dash messages sent"""
    CC = structs.CarControl(enabled=True, longActive=True).as_reader()
    sent = []
    for frame in range(16):
      ret = self._update(car, button if 2 <= frame < 5 else 0, camera_speed if frame > 6 else self.camera_speed)
      for _ in range(2):  # each copy only once
        sent += [dat for addr, dat, bus in car.apply(CC, structs.CarControlSP(), 0)[1] if (addr, bus) == (0x166, 0)]
    self.camera_speed = camera_speed
    self.assertEqual(8, len(sent))
    self.assertEqual(sorted(range(8)), sorted(dat[4] >> 5 for dat in sent))
    self.assertTrue(all(dat[6:] == bytes.fromhex("505a") for dat in sent), sent)
    return ret.cruiseState.speed * CV.MS_TO_MPH, [dat[3] for dat in sent]

  def test_dash(self):
    car = self._interface()
    for button, camera_speed, expected in ((0, 20, 20), (SET, 20, 15), (SET, 20, 10), (0, 20, 10), (RES, 25, 25), (0, 25, 25)):
      before = car.CS.set_speed
      speed, dash = self._run(car, button, camera_speed)
      self.assertAlmostEqual(expected, speed, places=4)
      self.assertEqual({before or 20, expected}, set(dash))
      self.assertEqual(expected, dash[-1])

  def test_units(self):
    for imperial, unit in ((0, CV.KPH_TO_MS), (1, CV.MPH_TO_MS)):
      car = self._interface()
      for _ in range(2):
        ret = self._update(car, camera_speed=45, imperial=imperial)
      self.assertAlmostEqual(45 * unit, ret.cruiseState.speed, places=4)

  def test_only_with_openpilot_longitudinal(self):
    car = self._interface(alpha_long=False)
    for button in (0, 0, SET, SET, 0, 0):
      ret = self._update(car, button)
    self.assertAlmostEqual(20 * CV.MPH_TO_MS, ret.cruiseState.speed, places=4)
    can_sends = car.apply(structs.CarControl(enabled=True).as_reader(), structs.CarControlSP(), 0)[1]
    self.assertNotIn(0x166, [msg[0] for msg in can_sends])


if __name__ == "__main__":
  unittest.main()
