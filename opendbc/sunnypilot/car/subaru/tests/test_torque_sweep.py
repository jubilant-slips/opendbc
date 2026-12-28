import unittest

import numpy as np

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.values import CAR
from opendbc.can import CANPacker
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP, SubaruSafetyFlagsSP

LEVELS = (2047, 2243, 2350)


def get_interface(candidate, sweep):
  CarInterface = interfaces[candidate]
  fingerprint = gen_empty_fingerprint()
  CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, [{"SubaruTorqueSweep": sweep}])
  return CarInterface(CP, CP_SP)


class TestTorqueSweep(unittest.TestCase):
  def test_flags(self):
    for candidate in CAR:
      for sweep in (0, 1):
        CI = get_interface(candidate, sweep)
        on = bool(sweep) and candidate == CAR.SUBARU_OUTBACK_PREGLOBAL_2018
        self.assertEqual(on, bool(CI.CP_SP.flags & SubaruFlagsSP.TORQUE_SWEEP), candidate)
        self.assertEqual(on, bool(CI.CP_SP.safetyParam & SubaruSafetyFlagsSP.TORQUE_SWEEP), candidate)

  def _drive(self, sweep, torque, speeds, driver_torque=0):
    """Runs the controller against the safety code, returns the torque it sent"""
    CI = get_interface(CAR.SUBARU_OUTBACK_PREGLOBAL_2018, sweep)
    CI.update([(0, [])])  # the parser adds messages on first read
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(CI.CP_SP.safetyParam)
    safety.set_safety_hooks(CI.CP.safetyConfigs[0].safetyModel.raw, CI.CP.safetyConfigs[0].safetyParam)
    safety.init_tests()
    packer = CANPacker("subaru_outback_2019_generated")

    CC = structs.CarControl()
    CC.enabled = CC.latActive = True
    CC.actuators.torque = torque
    sent = []
    for frame, speed in enumerate(speeds):
      safety.set_timer(frame * 10000)
      wheel = dict.fromkeys(("FR", "FL", "RR", "RL"), speed * 3.6)
      for name, values in (("Wheel_Speeds", wheel), ("Steering_Torque", {"Steer_Torque_Sensor": -driver_torque})):
        addr, dat, bus = packer.make_can_msg(name, 0, values)
        safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
      safety.set_controls_allowed(True)

      CI.CS.out.vEgoRaw = float(speed)
      CI.CS.out.steeringTorque = float(driver_torque)
      _, can_sends = CI.apply(CC.as_reader(), structs.CarControlSP(), frame * 10000000)
      for addr, dat, bus in can_sends:
        if addr == 0x164:
          self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), (frame, speed, sent[-1:]))
          sent.append(CI.CC.apply_torque_last)
    return sent

  def test_reaches_level(self):
    for level in LEVELS:
      for sign in (-1, 1):
        for speed in (3., 4.5, 6.7, 8.9):
          sent = self._drive(1, sign * level / 2047, [speed] * 300)
          self.assertEqual(sign * level, sent[-1])

  def test_normal_limit_without_sweep(self):
    for sign in (-1, 1):
      sent = self._drive(0, sign * 2350 / 2047, [6.7] * 300)
      self.assertEqual(2047, max(abs(t) for t in sent))

  def test_never_near_the_fault(self):
    # whatever is asked for, at any speed
    for sign in (-1, 1):
      for speed in (0., 4.5, 8.9):
        self.assertEqual(2350, max(abs(t) for t in self._drive(1, sign * 2., [speed] * 300)))

  def test_steering_fault(self):
    for candidate in (CAR.SUBARU_OUTBACK_PREGLOBAL_2018, CAR.SUBARU_OUTBACK_PREGLOBAL, CAR.SUBARU_LEGACY_PREGLOBAL):
      # as logged on a 2019 Outback just before and just after the flag came on
      for dat, fault in (("4900b827fbf4f320", False), ("4b00b457037bf020", candidate == CAR.SUBARU_OUTBACK_PREGLOBAL_2018)):
        CI = get_interface(candidate, 0)
        CI.update([(0, [])])
        ret = CI.update([(10_000_000, [CanData(0x371, bytes.fromhex(dat), 0)])])[0]
        self.assertEqual(fault, ret.steerFaultPermanent, (candidate, dat))

  def test_speeding_up_and_down(self):
    # the safety code never refuses a frame while the limit changes with speed
    speeds = np.concatenate([np.full(200, 8.), np.linspace(8., 16., 300), np.full(100, 16.), np.linspace(16., 8., 300)])
    sent = self._drive(1, 2350 / 2047, speeds)
    self.assertEqual(2350, max(sent))
    self.assertEqual(2047, sent[275])

  def test_driver_override(self):
    for sign in (-1, 1):
      sent = self._drive(1, sign * 2350 / 2047, [4.5] * 300, driver_torque=-sign * 120)
      self.assertEqual(0, sent[-1])


if __name__ == "__main__":
  unittest.main()
