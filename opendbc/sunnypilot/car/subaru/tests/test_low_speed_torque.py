import unittest

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.values import CAR
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP, SubaruSafetyFlagsSP

MPH = 0.44704


def get_interface(candidate, enabled):
  CarInterface = interfaces[candidate]
  fingerprint = gen_empty_fingerprint()
  CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, [{"SubaruLowSpeedTorque": enabled}])
  return CarInterface(CP, CP_SP)


class TestLowSpeedTorque(unittest.TestCase):
  def test_flags(self):
    for candidate in CAR:
      for enabled in (0, 1):
        CI = get_interface(candidate, enabled)
        on = bool(enabled) and candidate == CAR.SUBARU_OUTBACK_PREGLOBAL_2018
        self.assertEqual(on, bool(CI.CP_SP.flags & SubaruFlagsSP.LOW_SPEED_TORQUE), candidate)
        self.assertEqual(on, bool(CI.CP_SP.safetyParam & SubaruSafetyFlagsSP.LOW_SPEED_TORQUE), candidate)

  def _drive(self, enabled, torque, speeds, driver_torque=0):
    """Runs the controller against the safety code, returns the torque it sent and what it reports back to openpilot"""
    CI = get_interface(CAR.SUBARU_OUTBACK_PREGLOBAL_2018, enabled)
    CI.update([(0, [])])  # the parser adds messages on first read
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(CI.CP_SP.safetyParam)
    safety.set_safety_hooks(CI.CP.safetyConfigs[0].safetyModel.raw, CI.CP.safetyConfigs[0].safetyParam)
    safety.init_tests()
    packer = CANPacker("subaru_outback_2019_generated")

    CC = structs.CarControl()
    CC.enabled = CC.latActive = True
    sent, reported = [], []
    for frame, (speed, request) in enumerate(zip(speeds, np.broadcast_to(torque, len(speeds)), strict=True)):
      safety.set_timer(frame * 10000)
      wheel = dict.fromkeys(("FR", "FL", "RR", "RL"), speed * 3.6)
      for name, values in (("Wheel_Speeds", wheel), ("Steering_Torque", {"Steer_Torque_Sensor": driver_torque})):
        addr, dat, bus = packer.make_can_msg(name, 0, values)
        safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
      safety.set_controls_allowed(True)

      CC.actuators.torque = float(request)
      CI.CS.out.vEgoRaw = float(speed)
      CI.CS.out.steeringTorque = float(driver_torque)
      actuators, can_sends = CI.apply(CC.as_reader(), structs.CarControlSP(), frame * 10000000)
      for addr, dat, bus in can_sends:
        if addr == 0x164:
          self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), (frame, speed, sent[-1:]))
          sent.append(CI.CC.apply_torque_last)
          reported.append(actuators.torque)
    return np.array(sent), np.array(reported)

  def test_limit(self):
    for mph, limit in ((0, 2350), (5, 2350), (10, 2350), (15, 2349), (20, 2242), (25, 2134), (29.1, 2047), (40, 2047), (75, 2047)):
      for sign in (-1, 1):
        sent, reported = self._drive(1, sign, [mph * MPH] * 300)
        self.assertAlmostEqual(sign * limit, sent[-1], delta=1, msg=mph)
        self.assertAlmostEqual(sign, reported[-1], places=3)  # openpilot has to see that it is at the limit
        self.assertEqual(2047, abs(self._drive(0, sign, [mph * MPH] * 300)[0]).max())

  def test_never_near_the_fault(self):
    for speed in np.arange(0, 40, 0.5):
      self.assertLessEqual(self._drive(1, 2., [speed] * 200)[0].max(), 2350)

  def test_scales_with_the_limit(self):
    for request in (0.25, 0.5, 0.75):
      self.assertAlmostEqual(request * 2350, self._drive(1, request, [4.5] * 300)[0][-1], delta=1)
      self.assertAlmostEqual(request * 2047, self._drive(1, request, [15.] * 300)[0][-1], delta=1)

  def test_changing_speed_and_torque(self):
    # the safety code never refuses a frame, up to 50 m/s^2, about five times emergency braking
    rng = np.random.default_rng(0)
    t = np.arange(3000) / 100
    accel = np.repeat(rng.choice([-50, -10, 0, 10, 50], 300), 10)
    bouncing = 10 - np.abs(np.cumsum(accel) / 100 % 20 - 10)  # between 0 and 10 m/s
    for speeds in (8 + 8 * np.sin(t), 5 + bouncing, np.interp(t % 2, [0, 1, 2], [0, 20, 0])):
      self.assertLess(np.abs(np.diff(speeds)).max(), 0.51)
      for torque in (1., -1., np.sin(3 * t), np.sign(np.sin(2 * t)), np.repeat(rng.uniform(-1, 1, 300), 10)):
        for driver_torque in (0, 60, 90):
          self._drive(1, torque, speeds, driver_torque)

  def test_driver_override(self):
    for sign in (-1, 1):
      sent, _ = self._drive(1, sign, [4.5] * 300, driver_torque=-sign * 120)
      self.assertEqual(0, sent[-1])

  def test_steering_fault(self):
    for candidate in (CAR.SUBARU_OUTBACK_PREGLOBAL_2018, CAR.SUBARU_OUTBACK_PREGLOBAL, CAR.SUBARU_LEGACY_PREGLOBAL):
      # as logged on a 2019 Outback just before and just after the flag came on
      for dat, fault in (("4900b827fbf4f320", False), ("4b00b457037bf020", candidate == CAR.SUBARU_OUTBACK_PREGLOBAL_2018)):
        CI = get_interface(candidate, 0)
        CI.update([(0, [])])
        ret = CI.update([(10_000_000, [CanData(0x371, bytes.fromhex(dat), 0)])])[0]
        self.assertEqual(fault, ret.steerFaultPermanent, (candidate, dat))


if __name__ == "__main__":
  unittest.main()
