import random
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.longitudinal import LONG_TUNE
from opendbc.car.subaru.values import CAR, DBC
from opendbc.sunnypilot.car.subaru.set_speed import SetSpeed
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP

SET, RES = 2, 4  # Cruise_Button
TAP, HOLD = 6, 82  # frames, a short press and one just long enough for the first 1 mph step


class Car:
  """The camera, which gets the buttons first, and the car's cruise state that follows about 50 ms later"""
  def __init__(self, camera_speed, enabled, v_ego):
    self.minimum = 20
    self.camera_speed = camera_speed
    self.enabled = enabled
    self.v_ego = v_ego
    self.gas = False
    self.gas_release_frames = 1000
    self.gas_press = False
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
    self.gas_release_frames = 0 if self.gas else self.gas_release_frames + 1
    if button != self.button:
      if button == 0 and not self.engages and self.frames < 80:
        if self.button == SET and self.gas_press and round(self.v_ego) > self.camera_speed:
          self.camera_speed = round(self.v_ego)
        else:
          self.step(5)
      if button:
        self.gas_press = self.gas_release_frames <= 100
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
    speed = (self.camera_speed // step + 1) * step if up else (self.camera_speed - 1) // step * step
    self.camera_speed = min(max(speed, self.minimum), 90)

  def disengage(self):
    self.enabled = False
    self.history = [False] * 5


class TestSetSpeed(unittest.TestCase):
  CAMERA_AFTER_ONE_DOWN_AND_UP = 25  # from 20, while openpilot's is 20

  def setUp(self):
    self._reset()

  def _reset(self, camera_speed=20, enabled=True, v_ego=20.):
    self.set_speed = SetSpeed()
    self.car = Car(camera_speed, enabled, v_ego)
    self._run(0, 20)

  def _run(self, button, frames):
    for _ in range(frames):
      self.car.update(button)
      self.speed = self.set_speed.update(self.car.reported_speed, self.car.history[0], button, self.car.v_ego, self.car.gas, False)
    return self.speed

  def _press(self, button, frames=TAP):
    self._run(button, frames)
    return self._run(0, 20)

  def _taps(self, button, n):
    return [self._press(button) for _ in range(n)]

  def _disengage(self):
    self.car.disengage()
    return self._run(0, 50)

  def test_same_steps_down_and_up(self):
    self._reset(camera_speed=35)
    self.assertEqual([30, 25, 20, 15, 10, 5, 5], self._taps(SET, 7))
    self.assertEqual([10, 15, 20, 25, 30, 35], self._taps(RES, 6))
    self.assertEqual([30, 25, 20, 15, 10, 5], self._taps(SET, 6))

  def test_engage_at_current_speed(self):
    for v_ego, expected in ((0., 5), (3., 5), (6.6, 7), (15., 15), (15.4, 15), (19.4, 19), (19.6, 20), (20., 20), (33., 33)):
      for frames in (4, TAP, 16):  # cruise is reported after the shortest taps have ended
        for camera_speed in (0, 20, 45):
          self._reset(camera_speed, enabled=False, v_ego=v_ego)
          self.assertEqual(expected, self._press(SET, frames), (v_ego, frames))
          self.assertEqual((expected // 5 + 1) * 5, self._press(RES))

  def test_set_with_gas(self):
    # like the camera, SET takes the current speed if the driver went faster with the gas
    for v_ego in (22., 40.):
      for camera_speed in (20, 21):
        self._reset(camera_speed)
        self.car.gas = True
        self.car.v_ego = v_ego
        speeds = [self._run(SET, 1) for _ in range(TAP)] + [self._run(0, 1) for _ in range(60)]
        # without going lower or back in between
        self.assertEqual([camera_speed, v_ego], sorted(set(speeds)))
        self.assertEqual(speeds, sorted(speeds))
        self.assertEqual(v_ego, self.car.camera_speed)
        self.assertIsNone(self.set_speed.target)

  def test_set_with_gas_below_the_camera(self):
    # openpilot at 15, the camera at 30
    for v_ego, expected, camera_speed in ((17., 17, 25), (25., 25, 25), (30., 30, 25), (40., 40, 40)):
      self._reset()
      self._press(SET)
      self.car.camera_speed = 30
      self.assertEqual(15, self._run(0, 20))
      self.car.gas = True
      self.car.v_ego = v_ego
      self.assertEqual(expected, self._press(SET), v_ego)
      self.assertEqual(camera_speed, self.car.camera_speed, v_ego)
      self.assertEqual((expected // 5 + 1) * 5, self._press(RES), v_ego)

  def test_set_without_going_faster(self):
    self._press(SET)
    # the gas at or below the set speed
    self.car.gas = True
    self.car.v_ego = 15.
    self.assertEqual(10, self._press(SET))
    # faster than the set speed, but the gas released over a second ago
    self.car.gas = False
    self._run(0, 120)
    self.car.v_ego = 18.
    self.assertEqual(5, self._press(SET))

  def test_set_just_after_the_gas(self):
    # two taps on the road, 0.28 and 0.18 s after releasing the gas. The camera took the current speed.
    self.car.gas = True
    self._run(0, 20)
    self.car.gas = False
    self.car.v_ego = 32.4
    self._run(0, 28)
    self.assertEqual(32, self._press(SET))
    self.assertIsNone(self.set_speed.target)

    self._reset()
    self.car.v_ego = 14.
    self._press(SET)
    self._press(RES)
    self.assertEqual((20, self.CAMERA_AFTER_ONE_DOWN_AND_UP), (self.speed, self.car.camera_speed))
    self.car.gas = True
    self._run(0, 20)
    self.car.gas = False
    self.car.v_ego = 30.9
    self._run(0, 18)
    self.assertEqual(31, self._press(SET))
    self.assertEqual(31, self.car.camera_speed)

  def test_gas_release_time(self):
    # the logged taps closest to the limit
    for frames, expected in ((93, 30), (129, 15)):
      self._reset()
      self.car.gas = True
      self._run(0, 20)
      self.car.gas = False
      self.car.v_ego = 30.
      self._run(0, frames)
      self.assertEqual(expected, self._press(SET), frames)

  def test_hold_set_with_gas(self):
    # like the camera, it counts down from the set speed
    for camera_speed, expected in ((30, 27), (20, 17)):
      self._reset(camera_speed)
      self.car.gas = True
      self.car.v_ego = 40.
      self.assertEqual(expected, self._press(SET, HOLD + 2 * 75))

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

  def test_back_to_the_camera(self):
    # openpilot's set speed is lower than the camera's until the camera takes a new one
    self._press(SET)
    self.assertEqual([20, 25, 30], self._taps(RES, 3))
    self.assertEqual(35, self.car.camera_speed)
    self._disengage()
    self.assertEqual(30, self._press(RES))
    self._disengage()
    self.car.v_ego = 42.
    self.assertEqual(42, self._press(SET))
    self.assertIsNone(self.set_speed.target)

  def test_no_jump_when_engaging_above_the_camera_minimum(self):
    # the camera sends its previous set speed for a moment, which was seen jumping from 20 to 35 and then to 22
    for v_ego in (20., 22., 33., 50.):
      for frames in (4, TAP, 16):
        self._reset()
        self._press(SET)
        self._taps(RES, 3)
        self.assertEqual((30, 35), (self.speed, self.car.camera_speed))
        self._disengage()
        self.car.v_ego = v_ego
        speeds = [self._run(SET, 1) for _ in range(frames)] + [self._run(0, 1) for _ in range(60)]
        changes = [speed for i, speed in enumerate(speeds) if i == 0 or speed != speeds[i - 1]]
        self.assertEqual([30, round(v_ego)], changes)

  def test_camera_keeps_its_set_speed_when_engaging(self):
    # the camera has the last word, also if it doesn't take the current speed
    self._press(SET)
    self._taps(RES, 3)
    self._disengage()
    for i in range(60):
      speed = self.set_speed.update(35, True, SET if i < TAP else 0, 25., False, False)
      self.assertEqual(25 if i < 30 else 35, speed)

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
    self.assertEqual(18, self._press(RES, HOLD))
    self.assertEqual(20, self._press(RES))  # a tap goes to the next multiple of 5
    self.assertEqual(5, self._press(SET, 2000))
    # on through the camera's minimum, both ways
    self.assertEqual(23, self._press(RES, HOLD + 17 * 75))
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
        self.assertEqual(15, self._run(0, 20))

  def test_maximum(self):
    self._press(SET)
    self.assertEqual(90, self._taps(RES, 20)[-1])

  def test_other_buttons(self):
    self._press(SET)
    for button in (1, 6, 7):
      self.assertEqual(15, self._press(button))

  def test_metric(self):
    # always the camera's, whatever was pressed before
    self._press(SET)
    self.assertEqual(15, self.speed)
    for enabled in (False, True):
      for button in (0, SET, 0, SET, 0, RES, 0):
        for _ in range(HOLD):
          self.assertEqual(30, self.set_speed.update(30, enabled, button, 15., False, True))
    self.assertEqual(20, self.set_speed.update(20, True, 0, 15., False, False))


class TestHoldResume(TestSetSpeed):
  """openpilot keeps RES from the car while its own set speed is below the car's minimum"""
  CAMERA_AFTER_ONE_DOWN_AND_UP = 20

  def _reset(self, camera_speed=20, enabled=True, v_ego=20.):
    self.set_speed = SetSpeed(can_hold_resume=True)
    self.car = Car(camera_speed, enabled, v_ego)
    self._run(0, 20)

  def _run(self, button, frames):
    for _ in range(frames):
      # the car reports its state late, and gets the button after openpilot has seen it
      self.speed = self.set_speed.update(self.car.reported_speed, self.car.history[0], button, self.car.v_ego, self.car.gas, False)
      self.car.update(0 if self.set_speed.hold_resume else button)
    return self.speed

  def _check_in_sync(self):
    self.assertEqual(max(self.speed, 20), self.car.camera_speed)
    self.assertEqual(self.speed < 20, self.set_speed.target is not None)

  def test_always_in_sync(self):
    rng = random.Random(0)
    for _ in range(20):
      self._reset(camera_speed=rng.choice((20, 25, 40)))
      for _ in range(40):
        self._press(rng.choice((SET, RES)), rng.choice((4, TAP, 16, 60, HOLD, HOLD + 75, HOLD + 400)))
        self._check_in_sync()
        if rng.random() < 0.15:
          self._disengage()
          self.car.v_ego = rng.uniform(0., 50.)
          self._press(rng.choice((SET, RES)))
          self._check_in_sync()

  def test_gas_in_sync(self):
    for v_ego in (12., 17., 19., 22., 40.):
      self._reset()
      self._taps(SET, 2)
      self.car.gas = True
      self.car.v_ego = v_ego
      self.assertEqual(v_ego, self._press(SET))
      self._check_in_sync()

  def test_back_to_the_camera(self):
    self._taps(SET, 3)
    for expected, car in ((10, 20), (15, 20), (20, 20), (25, 25), (30, 30)):
      self.assertEqual(expected, self._press(RES))
      self.assertEqual(car, self.car.camera_speed)

  def test_hold(self):
    self.assertEqual(17, self._press(SET, HOLD + 2 * 75))
    self.assertEqual(18, self._press(RES, HOLD))
    self.assertEqual(20, self._press(RES))
    self.assertEqual(5, self._press(SET, 2000))
    # one press doesn't go on past the minimum, the car would only see the end of it
    self.assertEqual(20, self._press(RES, HOLD + 30 * 75))
    self._check_in_sync()
    self.assertEqual(23, self._press(RES, HOLD + 2 * 75))
    self._check_in_sync()

  def test_set_with_gas_below_the_camera(self):
    # should not happen, but they get back in sync if the car's set speed is higher while openpilot's is below 20
    for v_ego, gas in ((14., False), (17., True), (25., True), (30., True), (40., True)):
      self._reset()
      self._press(SET)
      self.car.camera_speed = 30
      self.assertEqual(15, self._run(0, 20))
      self.car.gas, self.car.v_ego = gas, v_ego
      self.assertLessEqual(self._press(SET), max(v_ego, 15))
      self.assertLessEqual(self.speed, self.car.camera_speed)
      self.car.gas = False
      self._run(0, 120)
      self._taps(SET, 4)
      self._check_in_sync()
      self._taps(RES, 5)
      self._check_in_sync()

  def test_never_without_cruise(self):
    # the press that resumes always reaches the car
    self._press(SET)
    self._disengage()
    for _ in range(TAP):
      self._run(RES, 1)
      self.assertFalse(self.set_speed.hold_resume)
    self.assertEqual(15, self._run(0, 20))

  def test_no_jump_when_engaging_above_the_camera_minimum(self):
    # the car's set speed is never above openpilot's, so SET goes straight to the current speed
    for v_ego in (20., 22., 33., 50.):
      self._reset()
      self._press(SET)
      self._taps(RES, 3)
      self.assertEqual((30, 30), (self.speed, self.car.camera_speed))
      self._disengage()
      self.car.v_ego = v_ego
      speeds = [self._run(SET, 1) for _ in range(TAP)] + [self._run(0, 1) for _ in range(60)]
      changes = [speed for i, speed in enumerate(speeds) if i == 0 or speed != speeds[i - 1]]
      self.assertEqual([30] + [v_ego] * (v_ego != 30), changes)

  def test_camera_keeps_its_set_speed_when_engaging(self):
    for i in range(60):
      speed = self.set_speed.update(35, True, SET if i < TAP else 0, 25., False, False)
    self.assertEqual(35, speed)


class TestSetSpeedCar(unittest.TestCase):
  CAR = CAR.SUBARU_OUTBACK_PREGLOBAL_2018

  def setUp(self):
    self.packer = CANPacker(DBC[self.CAR][Bus.pt])

  def _interface(self, alpha_long=True, eyesight_cruise_off=False):
    fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.engine, fwVersion=LONG_TUNE[self.CAR][0].engine_fw[0])]
    CI = interfaces[self.CAR]
    CP = CI.get_params(self.CAR, gen_empty_fingerprint(), fw, alpha_long=alpha_long, is_release=False, docs=False)
    CP_SP = CI.get_params_sp(CP, self.CAR, gen_empty_fingerprint(), fw, alpha_long=alpha_long, is_release_sp=False, docs=False)
    if eyesight_cruise_off:
      CP_SP.flags |= SubaruFlagsSP.EYESIGHT_CRUISE_OFF
    car = CI(CP, CP_SP)
    self.frame = 0
    self._update(car)  # the parser adds messages on first read
    return car

  def _update(self, car, button=0, camera_speed=20, imperial=1, v_ego=0., pedal=0):
    msgs = [("CruiseControl", 0, {"Cruise_On": 1, "Cruise_Activated": 1}), ("Dash_State2", 0, {"UNITS": imperial}),
            ("Engine_Temp", 0, {"Saved_Speed": camera_speed}), ("ES_Distance", 2, {"Cruise_Button": button}), ("Throttle", 0, {"Throttle_Pedal": pedal}),
            ("Wheel_Speeds", 0, dict.fromkeys(("FL", "FR", "RL", "RR"), v_ego * CV.MPH_TO_KPH))]
    if self.frame % 2 == 0:
      msgs.append(("ES_DashStatus", 2, {"Cruise_Set_Speed": camera_speed, "COUNTER": self.frame // 2 % 8, "Signal8": 0x5A5}))
    self.frame += 1
    return car.update([(self.frame * 20_000_000, [CanData(*self.packer.make_can_msg(*msg)) for msg in msgs])])[0]

  def _run(self, car, button=0):
    """Returns the set speed and the dash messages sent"""
    CC = structs.CarControl(enabled=True, longActive=True).as_reader()
    sent = []
    for frame in range(16):
      ret = self._update(car, button if 2 <= frame < 5 else 0)
      for _ in range(2):  # each copy only once
        sent += [dat for addr, dat, bus in car.apply(CC, structs.CarControlSP(), 0)[1] if (addr, bus) == (0x166, 0)]
    self.assertEqual(8, len(sent))
    self.assertEqual(sorted(range(8)), sorted(dat[4] >> 5 for dat in sent))
    self.assertTrue(all(dat[6:] == bytes.fromhex("505a") for dat in sent), sent)
    return ret.cruiseState.speed * CV.MS_TO_MPH, [dat[3] for dat in sent]

  def test_dash(self):
    car = self._interface()
    for button, expected in ((0, 20), (SET, 15), (SET, 10), (RES, 15), (0, 15)):
      before = car.CS.set_speed
      speed, dash = self._run(car, button)
      self.assertAlmostEqual(expected, speed, places=4)
      self.assertEqual({before or 20, expected}, set(dash))
      self.assertEqual(expected, dash[-1])

  def test_set_with_gas(self):
    for pedal, expected in ((0, 15), (50, 40)):
      car = self._interface()
      for frame in range(300):
        ret = self._update(car, SET if 280 <= frame < 286 else 0, v_ego=40., pedal=pedal)
      self.assertAlmostEqual(expected, ret.cruiseState.speed * CV.MS_TO_MPH, places=4)

  def test_hold_resume(self):
    # with the camera's cruise off, RES reaches the car only when openpilot's set speed is at the car's minimum or higher
    for eyesight_cruise_off, expected, set_speed in ((False, [SET, RES, RES], 25), (True, [SET, RES], 20)):
      car = self._interface(eyesight_cruise_off=eyesight_cruise_off)
      sent = []
      for button in (SET, RES, RES):
        for frame in range(30):
          self._update(car, button if 5 <= frame < 15 else 0)
          CC = structs.CarControl(enabled=True, longActive=True).as_reader()
          sent += [dat[6] & 0x7 for addr, dat, bus in car.apply(CC, structs.CarControlSP(), 0)[1] if (addr, bus) == (0x161, 0)]
      presses = [b for i, b in enumerate(sent) if b and (i == 0 or b != sent[i - 1])]
      self.assertEqual(expected, presses)
      self.assertEqual(set_speed, car.CS.set_speed)  # the car's stays at 20 in this test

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
