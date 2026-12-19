#!/usr/bin/env python3
import json
import unittest
from pathlib import Path

import numpy as np

from opendbc.car.structs import CarParams
from opendbc.car.subaru.values import SubaruSafetyFlags
from opendbc.sunnypilot.car.subaru.values_ext import SubaruSafetyFlagsSP
import opendbc.safety.tests.common as common
from opendbc.car.common.conversions import Conversions as CV
from opendbc.safety.tests import test_subaru
from opendbc.safety.tests.libsafety import libsafety_py

# real camera ES_Brake frames from four pre-collision braking events and the camera's ACC braking (see "source")
AEB_EVENTS = json.loads((Path(__file__).parent / "subaru_preglobal_aeb_events.json").read_text())
class TestSubaruPreglobalSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  SAFETY_MODEL = CarParams.SafetyModel.subaruPreglobal

  DBC = "subaru_outback_2015_generated"
  TX_MSGS = [[0x161, 0], [0x164, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x164, 0x161)}
  FWD_BLACKLISTED_ADDRS = {2: [0x161, 0x164]}

  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 75
  DRIVER_TORQUE_FACTOR = 10

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", 0, values)

  def _user_brake_msg(self, brake):
    values = {"Brake_Pedal": brake}
    return self.packer.make_can_msg_safety("Brake_Pedal", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Command": torque, "LKAS_Active": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", 0, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", 0, values)
class TestSubaruPreglobalReversedDriverTorqueSafety(TestSubaruPreglobalSafety):
  SAFETY_PARAM = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE

  DBC = "subaru_outback_2019_generated"


class TestSubaruPreglobalOutback2018Safety(TestSubaruPreglobalReversedDriverTorqueSafety):
  SAFETY_PARAM = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE | SubaruSafetyFlags.PREGLOBAL_OUTBACK_2018_TORQUE

  MAX_TORQUE_LOOKUP = [0], [2243]


class TestSubaruPreglobalStopAndGoSafety(TestSubaruPreglobalSafety):
  _safety_param_sp = SubaruSafetyFlagsSP.STOP_AND_GO

  TX_MSGS = TestSubaruPreglobalSafety.TX_MSGS + [[0x140, 2], [0xD1, 2]]


class TestSubaruPreglobalLongitudinalSafety(TestSubaruPreglobalReversedDriverTorqueSafety, common.LongitudinalGasBrakeSafetyTest):
  SAFETY_PARAM = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE | SubaruSafetyFlags.LONG

  TX_MSGS = TestSubaruPreglobalSafety.TX_MSGS + [[0x160, 0], [0x162, 0], [0xD3, 2], [0x140, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x164, 0x161, 0x160, 0x162), 2: (0xD3, 0x140)}
  FWD_BLACKLISTED_ADDRS = {2: [0x160, 0x161, 0x162, 0x164], 0: [0xD3, 0x140]}

  GEN1 = test_subaru.TestSubaruLongitudinalSafetyBase
  MIN_GAS = GEN1.MIN_GAS
  INACTIVE_GAS = GEN1.INACTIVE_GAS
  MAX_POSSIBLE_GAS = 2**13
  MIN_BRAKE = GEN1.MIN_BRAKE
  MAX_BRAKE = GEN1.MAX_BRAKE
  MAX_POSSIBLE_BRAKE = 2**16
  MAX_RPM = GEN1.MAX_RPM

  # mirrors SUBARU_PG_MAX_GAS_LOOKUP in opendbc/safety/modes/subaru_preglobal.h
  MAX_GAS_BP = [3., 8., 15.5]
  MAX_GAS_V = [2330., 4090., 4590.]

  @classmethod
  def _max_gas_at(cls, speed):
    return int(np.interp(speed + 1., cls.MAX_GAS_BP, cls.MAX_GAS_V))

  def setUp(self):
    super().setUp()
    self.MAX_GAS = self._max_gas_at(0.)

  def test_gas_ceiling_follows_speed(self):
    self.safety.set_controls_allowed(True)
    for speed in (0., 5., 10., 20., 35.):
      with self.subTest(speed=speed):
        for _ in range(6):
          self.assertTrue(self._rx(self._speed_msg(speed * CV.MS_TO_KPH)))
        limit = self._max_gas_at(self.safety.get_vehicle_speed_max())
        self.assertTrue(self._tx(self._send_gas_msg(limit)))
        self.assertFalse(self._tx(self._send_gas_msg(limit + 1)))

  def test_rpm_safety_check(self):
    self._generic_limit_safety_check(self._send_rpm_msg, 0, self.MAX_RPM, 0, 2**16, 1)

  def _brake_type_msg(self, bus, cruise_braking, pedal):
    return self.packer.make_can_msg_safety("Brake_Type", bus, {"Brake_Cruise_On": cruise_braking, "Brake_Pedal_On": pedal})

  def test_brake_type_copy_keeps_the_pedal_honest(self):
    for pedal in (0, 1):
      for _ in range(10):
        self.assertTrue(self._rx(self._brake_type_msg(0, 0, pedal)))
      for cruise_braking in (0, 1):
        self.assertTrue(self._tx(self._brake_type_msg(2, cruise_braking, pedal)))
        self.assertFalse(self._tx(self._brake_type_msg(2, cruise_braking, 1 - pedal)))

  def _cam_throttle_msg(self, pedal_raw):
    msg = self.packer.make_can_msg_safety("Throttle", 2, {})
    msg[0].data[0] = pedal_raw
    return msg

  def _car_throttle_msg(self, pedal_raw):
    msg = self.packer.make_can_msg_safety("Throttle", 0, {})
    msg[0].data[0] = pedal_raw
    return msg

  def test_throttle_copy_keeps_the_pedal_honest(self):
    for pedal in (0, 30, 5):
      for _ in range(10):
        self.assertTrue(self._rx(self._car_throttle_msg(pedal)))
      self.assertTrue(self._tx(self._cam_throttle_msg(pedal)))
      self.assertFalse(self._tx(self._cam_throttle_msg(pedal + 1)))

  def test_throttle_copy_gas_tap_only_below_walking_pace_while_engaged(self):
    for _ in range(10):
      self.assertTrue(self._rx(self._car_throttle_msg(0)))
    for controls_allowed in (False, True):
      for v_ms in (0.0, 1.0, 5.0):
        self.safety.set_controls_allowed(controls_allowed)
        self._reset_speed_measurement(v_ms * CV.MS_TO_KPH)
        self.assertEqual(controls_allowed and v_ms < 2., self._tx(self._cam_throttle_msg(5)), (controls_allowed, v_ms))

  def _send_brake_msg(self, brake, warning=0, pcb=0, warning_2=0):
    values = {"Brake_Pressure": brake, "Pre_Collision_Warning": warning, "Pre_Collision_Brake": pcb,
              "Pre_Collision_Warning_2": warning_2}
    return self.packer.make_can_msg_safety("ES_Brake", 0, values)

  # Stock pre-collision braking (safety.subaru_stock_aeb), from four events on a 2019 Outback 2.5:
  # pre-charge is Cruise_Brake_Active with 5-20 counts and the car's cruise off, the warning is bits 16
  # and 27, and the braking stage is bit 19 with Cruise_Brake_Active off

  def _cam_brake_msg(self, brake, warning=0, pcb=0, active=0, warning_2=None):
    values = {"Brake_Pressure": brake, "Pre_Collision_Warning": warning, "Pre_Collision_Brake": pcb,
              "Cruise_Brake_Active": active, "Pre_Collision_Warning_2": warning if warning_2 is None else warning_2,
              "Cruise_Activated": 1}
    return self.packer.make_can_msg_safety("ES_Brake", 2, values)

  def _cam_forwarded(self, addr):
    return self.safety.safety_fwd_hook(2, addr) == 0

  def _burst_forwarded(self):
    forwarded = [self._cam_forwarded(addr) for addr in (0x160, 0x161, 0x162)]
    self.assertEqual(len(set(forwarded)), 1, "ES_Brake, ES_Distance and ES_Status go together")
    return forwarded[0]

  def _ours_allowed(self, brake=100):
    allowed = [self._tx(self._send_brake_msg(brake)), self._tx(self._send_rpm_msg(1000)),
               self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1))]
    self.assertEqual(len(set(allowed)), 1, "openpilot's ES_Brake, ES_Distance and ES_Status go together")
    return allowed[0]

  def test_stock_aeb_passthrough(self):
    """The camera's burst is forwarded and openpilot's refused from the camera's braking stage with at least
    openpilot's brake until its event has ended and it asks no more than openpilot."""
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.assertTrue(self._tx(self._send_brake_msg(100)))

    self.assertTrue(self._rx(self._cam_brake_msg(0)))
    self.assertFalse(self._burst_forwarded())
    self.assertTrue(self._ours_allowed())

    # a weaker stock request never replaces a stronger one of ours
    self.assertTrue(self._rx(self._cam_brake_msg(50, pcb=1)))
    self.assertFalse(self._burst_forwarded())
    self.assertTrue(self._ours_allowed())

    # nor does a braking stage without pressure, even against no brake of ours
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    self.assertTrue(self._rx(self._cam_brake_msg(0, pcb=1)))
    self.assertFalse(self._burst_forwarded())

    self.assertTrue(self._tx(self._send_brake_msg(100)))
    self.assertTrue(self._rx(self._cam_brake_msg(1111, pcb=1)))
    self.assertTrue(self._burst_forwarded())
    self.assertFalse(self._ours_allowed())
    # latched: the camera easing off mid-event does not hand the brake back
    self.assertTrue(self._rx(self._cam_brake_msg(10, pcb=1)))
    self.assertTrue(self._burst_forwarded())
    # but the camera asking for nothing does, its warning still on: it lingers after the braking stage
    self.assertTrue(self._rx(self._cam_brake_msg(0, warning=1, pcb=1)))
    self.assertFalse(self._burst_forwarded())
    self.assertTrue(self._ours_allowed())
    self.assertTrue(self._rx(self._cam_brake_msg(1111, pcb=1)))
    self.assertTrue(self._burst_forwarded())
    # nor does the event ending while the camera still asks for more than we do
    self.assertTrue(self._rx(self._cam_brake_msg(150)))
    self.assertTrue(self._burst_forwarded())
    self.assertFalse(self._ours_allowed())
    self.assertTrue(self._rx(self._cam_brake_msg(100)))
    self.assertFalse(self._burst_forwarded())
    self.assertTrue(self._ours_allowed())

  def test_collision_warning_opens_the_latch(self):
    # either warning bit alone, with or without the braking stage, with cruise engaged
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    for warning, warning_2 in ((1, 0), (0, 1), (1, 1)):
      with self.subTest(warning=warning, warning_2=warning_2):
        self.assertTrue(self._tx(self._send_brake_msg(0)))
        self.assertTrue(self._rx(self._cam_brake_msg(10, active=1)))
        self.assertFalse(self._burst_forwarded())

        self.assertTrue(self._rx(self._cam_brake_msg(10, warning=warning, warning_2=warning_2, active=1)))
        self.assertTrue(self._burst_forwarded())
        self.assertFalse(self._ours_allowed(0))

        # the warning ending releases it only once the camera asks no more than openpilot
        self.assertTrue(self._rx(self._cam_brake_msg(10, active=1)))
        self.assertTrue(self._burst_forwarded())
        self.assertTrue(self._rx(self._cam_brake_msg(0)))
        self.assertFalse(self._burst_forwarded())
        self.assertTrue(self._ours_allowed(0))

  def test_ordinary_camera_braking_is_not_forwarded(self):
    # with the car's cruise engaged the camera's ACC braking carries no warning or braking stage, whatever it
    # asks for: 620 is the most logged on ten stock routes
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    for brake in (5, 100, 346, 620):
      self.assertTrue(self._rx(self._cam_brake_msg(brake, active=1)))
      self.assertFalse(self._burst_forwarded(), brake)

  def test_precharge_with_cruise_off_is_forwarded(self):
    """The pre-charge led the warning by 0.9 s on one logged event; with the car's cruise off a brake of the
    camera's own is pre-collision and opens the latch on the same terms."""
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self.assertTrue(self._rx(self._cam_brake_msg(5)))
    self.assertFalse(self._burst_forwarded())

    self.assertTrue(self._rx(self._cam_brake_msg(5, active=1)))
    self.assertTrue(self._burst_forwarded())
    self.assertFalse(self._tx(self._send_brake_msg(0)))

    # released once it stops asking
    self.assertTrue(self._rx(self._cam_brake_msg(0)))
    self.assertFalse(self._burst_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(0)))

  def test_no_aeb_claim(self):
    # only the camera claims pre-collision braking or warns
    self.safety.set_controls_allowed(True)
    for bits in ({"warning": 1}, {"pcb": 1}, {"warning_2": 1}):
      self.assertFalse(self._tx(self._send_brake_msg(100, **bits)), bits)
    self.assertTrue(self._tx(self._send_brake_msg(100)))

  # *** replay of the logged events ***

  @staticmethod
  def _logged_frame(hex_dat):
    dat = bytes.fromhex(hex_dat)
    raw = int.from_bytes(dat, "little")
    return libsafety_py.make_CANPacket(0x160, 2, dat), raw & 0xFFFF, raw

  def _replay(self, frames, cruise_engaged, our_brake=0):
    """What the car's brake module gets from each camera frame: the camera's pressure while the burst is
    forwarded, else openpilot's; and whether openpilot's own frame was let through."""
    self.safety.set_controls_allowed(cruise_engaged)
    self.assertTrue(self._rx(self._pcm_status_msg(cruise_engaged)))
    self.assertEqual(self._tx(self._send_brake_msg(our_brake)), True)
    out = []
    for hex_dat in frames:
      msg, pressure, raw = self._logged_frame(hex_dat)
      self.assertTrue(self._rx(msg))
      forwarded = self._burst_forwarded()
      ours_sent = self._tx(self._send_brake_msg(our_brake))
      self.assertNotEqual(forwarded, ours_sent, "exactly one ES_Brake reaches the car")
      out.append((pressure, raw, pressure if forwarded else our_brake))
    return out

  def test_logged_events_reach_the_brake_whole_with_cruise_off(self):
    """openpilot longitudinal disengaged, as on every logged event: each frame the camera put pressure on
    reaches the car, from the first 5-count pre-charge to the release, and the burst is ours again after."""
    for event in AEB_EVENTS["events"]:
      with self.subTest(event=event["label"]):
        out = self._replay(event["es_brake"], cruise_engaged=False)
        self.assertEqual([got for _, _, got in out], [pressure for pressure, _, _ in out])
        self.assertEqual(max(got for _, _, got in out), max(pressure for pressure, _, _ in out))
        self.assertFalse(self._burst_forwarded())

  def test_logged_events_take_the_brake_from_openpilot_engaged(self):
    """openpilot longitudinal engaged and braking 100 (the logs are cruise off, so the camera's pre-charge alone
    does not count here): from its first warning or braking-stage frame asking at least 100, the camera has
    the brake, until it asks no more, and the car never gets less than openpilot asked for."""
    for event in AEB_EVENTS["events"]:
      with self.subTest(event=event["label"]):
        out = self._replay(event["es_brake"], cruise_engaged=True, our_brake=100)
        self.assertEqual(max(got for _, _, got in out), max(pressure for pressure, _, _ in out))
        for i, (pressure, raw, got) in enumerate(out):
          if pressure >= 100 and raw >> 19 & 1:
            self.assertEqual(got, pressure, f"frame {i}: the braking stage has the brake")
          # less than openpilot only as the camera eases off mid-event, never from a camera asking for nothing
          self.assertTrue(got == 100 or got == pressure > 0, f"frame {i}: camera {pressure}, car got {got}")

  def test_logged_acc_braking_is_never_forwarded(self):
    # every distinct frame of the camera's ACC braking with the car's cruise engaged, up to 620 counts
    self.assertGreater(AEB_EVENTS["acc_braking_count"], 5000)
    out = self._replay(AEB_EVENTS["acc_braking_frames"], cruise_engaged=True)
    self.assertEqual(max(pressure for pressure, _, _ in out), 620)
    self.assertEqual({got for _, _, got in out}, {0})

  def test_camera_frames_reach_the_latch_only_from_the_camera(self):
    # openpilot's own ES_Brake on the car bus never opens it, nor does a camera frame on the car bus
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    msg = self.packer.make_can_msg_safety("ES_Brake", 0, {"Brake_Pressure": 500, "Pre_Collision_Brake": 1})
    self._rx(msg)
    self.assertFalse(self._burst_forwarded())

  def _send_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("ES_Distance", 0, {"Cruise_Throttle": gas})

  def _send_rpm_msg(self, rpm):
    return self.packer.make_can_msg_safety("ES_Status", 0, {"Cruise_RPM": rpm})


class TestSubaruPreglobalOutback2018LongitudinalSafety(TestSubaruPreglobalLongitudinalSafety):
  SAFETY_PARAM = TestSubaruPreglobalLongitudinalSafety.SAFETY_PARAM | SubaruSafetyFlags.PREGLOBAL_OUTBACK_2018_TORQUE

  MAX_TORQUE_LOOKUP = [0], [2243]


class TestSubaruPreglobalLongitudinalStockAebOffSafety(TestSubaruPreglobalOutback2018LongitudinalSafety):
  """ALT_EXP_DISABLE_STOCK_AEB: the camera's ES burst stays openpilot's through its braking stage, its warning
  and its pre-charge, as stock openpilot does."""

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(common.ALTERNATIVE_EXPERIENCE.DISABLE_STOCK_AEB)

  def _burst_stays_ours(self, cam_frames):
    self.safety.set_controls_allowed(True)
    for frame in cam_frames:
      self.assertTrue(self._rx(frame))
    self.assertFalse(self._burst_forwarded())
    self.assertTrue(self._ours_allowed())

  def test_stock_aeb_passthrough(self):
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self._burst_stays_ours([self._cam_brake_msg(1111, pcb=1)])

  def test_collision_warning_opens_the_latch(self):
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self._burst_stays_ours([self._cam_brake_msg(100, warning=1)])

  def test_precharge_with_cruise_off_is_forwarded(self):
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self._burst_stays_ours([self._cam_brake_msg(20, active=1)])

  def test_logged_events_reach_the_brake_whole_with_cruise_off(self):
    for event in AEB_EVENTS["events"]:
      with self.subTest(event=event["label"]):
        self.assertEqual({got for _, _, got in self._replay(event["es_brake"], cruise_engaged=False)}, {0})

  def test_logged_events_take_the_brake_from_openpilot_engaged(self):
    for event in AEB_EVENTS["events"]:
      with self.subTest(event=event["label"]):
        self.assertEqual({got for _, _, got in self._replay(event["es_brake"], cruise_engaged=True, our_brake=100)}, {100})


if __name__ == "__main__":
  unittest.main()
