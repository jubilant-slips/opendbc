import hashlib
import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.longitudinal import LONG_TUNE, THROTTLE_INACTIVE, THROTTLE_MAX_ABS, THROTTLE_MIN, interp, preglobal_aeb_event
from opendbc.car.subaru.values import CAR, DBC, CarControllerParams, SubaruFlags, SubaruSafetyFlags
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP, SubaruSafetyFlagsSP

Ecu = structs.CarParams.Ecu


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruLongTune(unittest.TestCase):
  @staticmethod
  def _params(car, engine_fw):
    fw = [structs.CarParams.CarFw(ecu=Ecu.engine, fwVersion=engine_fw)]
    return interfaces[car].get_params(car, gen_empty_fingerprint(), fw, alpha_long=True, is_release=False, docs=False)

  def test_only_measured_engines(self):
    for car in FW_VERSIONS:
      for engine_fw in FW_VERSIONS[car].get((Ecu.engine, 0x7e0, None), []) + [b'\xc4\xa3@@\x07']:  # Outback 3.6R
        CP = self._params(car, engine_fw)
        expected = any(engine_fw in tune.engine_fw for tune in LONG_TUNE.get(car, ()))
        self.assertEqual(expected, CP.alphaLongitudinalAvailable, (car, engine_fw))
        self.assertEqual(expected, CP.openpilotLongitudinalControl)
        self.assertEqual(expected, bool(CP.safetyConfigs[0].safetyParam & SubaruSafetyFlags.LONG))

  def test_each_engine_gets_its_tune(self):
    # a made up second engine, so this is covered while every car has only one
    for car, tunes in LONG_TUNE.items():
      other = replace(tunes[0], engine_fw=(b"other",), actuator_delay=1.)
      with patch.dict(LONG_TUNE, {car: (*tunes, other)}):
        engine_fw = [(fw, tune) for tune in LONG_TUNE[car] for fw in tune.engine_fw]
        self.assertEqual(len(engine_fw), len({fw for fw, _ in engine_fw}), car)
        for fw, tune in engine_fw:
          CP = self._params(car, fw)
          self.assertAlmostEqual(tune.actuator_delay, CP.longitudinalActuatorDelay, places=5)
          self.assertIs(tune, interfaces[car](CP, structs.CarParamsSP()).CC.long.tune)

  def test_tables(self):
    for car, tune in ((car, tune) for car, tunes in LONG_TUNE.items() for tune in tunes):
      for name, (bp, v) in ((n, t) for n, t in vars(tune).items() if n not in ("engine_fw", "actuator_delay", "rpm_gain_down")):
        self.assertEqual(len(bp), len(v), (car, name))
        self.assertEqual(bp, sorted(set(bp)), (car, name))
      self.assertEqual(tune.throttle_hold[1], sorted(tune.throttle_hold[1]), car)
      self.assertGreater(min(tune.throttle_closed_decel[1]), 0, car)

  def test_acceleration_at_safety_limit(self):
    # what the car would do on a flat road at the most throttle safety allows
    for car, tune in ((car, tune) for car, tunes in LONG_TUNE.items() for tune in tunes):
      for v in np.arange(0., 40., 0.5):
        max_throttle = min(interp(v + 1., tune.throttle_max), THROTTLE_MAX_ABS)
        accel = (max_throttle - interp(v, tune.throttle_hold) - interp(v, tune.throttle_step)) / interp(v, tune.throttle_gain)
        self.assertLess(accel, 2.0, (car, v))


class TestSubaruPreglobalLong(unittest.TestCase):
  CAR = CAR.SUBARU_OUTBACK_PREGLOBAL_2018

  def setUp(self):
    self.packer = CANPacker(DBC[self.CAR][Bus.pt])
    self.tune = LONG_TUNE[self.CAR][0]
    CP = TestSubaruLongTune._params(self.CAR, self.tune.engine_fw[0])
    CP_SP = interfaces[self.CAR].get_params_sp(CP, self.CAR, gen_empty_fingerprint(), [], alpha_long=True, is_release_sp=False, docs=False)
    CP_SP.flags |= SubaruFlagsSP.STOP_AND_GO  # must do nothing with openpilot longitudinal
    self.CI = interfaces[self.CAR](CP, CP_SP)
    self.now = 0
    self._camera()
    self._camera()

  def test_eyesight_fault_alert_for_preglobal_longitudinal(self):
    # The approved fault response must report EyeSight faults only under pre-global openpilot longitudinal control.
    CP = self.CI.CP
    radar = self.CI.RadarInterface(CP, self.CI.CP_SP)
    for count, fault in enumerate((0, 1, 0), 1):
      msg = self._msg("ES_Distance", 2, {"Cruise_Fault": fault})
      result = radar.update([(count * 50_000_000, [msg])])
      self.assertIsNotNone(result)
      self.assertEqual(result.errors.radarFault, bool(fault))

    CP.openpilotLongitudinalControl = False
    self.assertIsNone(self.CI.RadarInterface(CP, self.CI.CP_SP).rcp)
    CP.openpilotLongitudinalControl = True
    CP.flags = 0
    self.assertIsNone(self.CI.RadarInterface(CP, self.CI.CP_SP).rcp)

  def _msg(self, name, bus, values):
    return CanData(*self.packer.make_can_msg(name, bus, values))

  def _update(self, msgs):
    self.now += 10_000_000
    self.CI.update([(self.now, msgs)])

  def _camera(self, cruise=1, distance=None, **es_brake):
    self._update([self._msg("CruiseControl", 0, {"Cruise_On": 1, "Cruise_Activated": cruise}),
                  self._msg("ES_Brake", 2, es_brake), self._msg("ES_Distance", 2, distance or {}), self._msg("ES_Status", 2, {})])

  def _control(self, accel, v_ego, frames=5, active=True, pitch=0.):
    """Returns the last of each message sent"""
    self.CI.CS.out.vEgo, self.CI.CS.out.standstill, self.CI.CS.out.aEgo = v_ego, v_ego == 0., accel
    CC = structs.CarControl(enabled=active, longActive=active, orientationNED=[0., pitch, 0.],
                            actuators=structs.CarControl.Actuators(accel=accel)).as_reader()
    parser = CANParser(DBC[self.CAR][Bus.pt], [("ES_Brake", 20), ("ES_Distance", 20), ("ES_Status", 20)], 0)
    for _ in range(frames):
      _, can_sends = self.CI.apply(CC, structs.CarControlSP(), self.now)
      self.assertNotIn(0xD1, [msg[0] for msg in can_sends])
      parser.update([(self.now, [CanData(*msg) for msg in can_sends])])
      throttle, brake = parser.vl["ES_Distance"]["Cruise_Throttle"], parser.vl["ES_Brake"]["Brake_Pressure"]
      self.assertFalse(brake > 0 and throttle > THROTTLE_INACTIVE, (throttle, brake))
    return parser.vl

  def test_inactive(self):
    vl = self._control(1., 10., active=False)
    self.assertEqual((THROTTLE_INACTIVE, 0, 0), (vl["ES_Distance"]["Cruise_Throttle"], vl["ES_Status"]["Cruise_RPM"], vl["ES_Brake"]["Brake_Pressure"]))

  def test_throttle(self):
    for v_ego in (5., 10., 20., 30.):
      hold = interp(v_ego, self.tune.throttle_hold)
      vl = self._control(0., v_ego, 200)
      self.assertAlmostEqual(hold, vl["ES_Distance"]["Cruise_Throttle"], delta=1)
      vl = self._control(0.5, v_ego, 200)
      expected = hold + interp(v_ego, self.tune.throttle_step) + 0.5 * interp(v_ego, self.tune.throttle_gain)
      self.assertAlmostEqual(expected, vl["ES_Distance"]["Cruise_Throttle"], delta=1)
      vl = self._control(-1.5, v_ego, 200)
      self.assertEqual(THROTTLE_MIN, vl["ES_Distance"]["Cruise_Throttle"])
      self.assertGreater(vl["ES_Brake"]["Brake_Pressure"], 0)
    # more throttle to hold speed uphill
    self.assertGreater(self._control(0., 20., 400, pitch=0.05)["ES_Distance"]["Cruise_Throttle"], interp(20., self.tune.throttle_hold))

  def test_hold_low_speed(self):
    # as in slow traffic. Small requests, up and down, must not switch the throttle.
    for v_ego in (4.5 * CV.MPH_TO_MS, 5. * CV.MPH_TO_MS, 6.5 * CV.MPH_TO_MS):
      self._control(-0.1, v_ego, 200)
      accels = np.concatenate([np.arange(-0.1, 0.5, 0.01), np.arange(0.5, -0.1, -0.01)]).tolist()
      throttles = [self._control(accel, v_ego, 5)["ES_Distance"]["Cruise_Throttle"] for accel in accels]
      self.assertLess(np.abs(np.diff(throttles)).max(), 80, v_ego)

  def test_closed_throttle_near_a_stop(self):
    self.assertEqual(THROTTLE_MIN, self._control(-0.1, 1., 200)["ES_Distance"]["Cruise_Throttle"])
    self.assertEqual(THROTTLE_MIN, self._control(0.2, 1., 200)["ES_Distance"]["Cruise_Throttle"])

  def test_pull_away(self):
    # throttle for 1 m/s^2 on a flat road, from 22 pull-aways of a 2019 Outback. They differ by
    # about 0.2 m/s^2, or 100 of throttle.
    for v_ego, throttle in ((0.95, 2190), (1.43, 2208), (2.04, 2246), (2.71, 2430)):
      self.assertAlmostEqual(throttle, self._control(1., v_ego, 200)["ES_Distance"]["Cruise_Throttle"], delta=100)

  def test_standstill_release(self):
    # the stock camera takes its standstill hold off in 0.15 s
    self.assertGreater(self._control(-2., 0., 200)["ES_Brake"]["Brake_Pressure"], 300)
    self.assertGreater(self._control(0., 0., 200)["ES_Brake"]["Brake_Pressure"], 100)
    self._control(-2., 0., 200)
    self.assertEqual(0, self._control(1.5, 0., 20)["ES_Brake"]["Brake_Pressure"])
    self.assertGreater(self._control(1.5, 0., 5)["ES_Distance"]["Cruise_Throttle"], THROTTLE_INACTIVE)
    # still gradual while the car is rolling
    self._control(-2., 0.5, 200)
    self.assertGreater(self._control(1.5, 0.5, 50)["ES_Brake"]["Brake_Pressure"], 0)

  def test_no_windup_at_standstill(self):
    # the request would keep growing until the car moves
    self.assertEqual(0., interp(0., self.tune.ki))

  def test_stop_and_go(self):
    # the brake finishes the stop, and is off before the throttle opens
    self.assertGreater(self._control(-0.5, 0.5, 200)["ES_Brake"]["Brake_Pressure"], 100)
    self._control(1., 0., 5)
    self.assertGreater(self._control(1., 0.5, 200)["ES_Distance"]["Cruise_Throttle"], THROTTLE_INACTIVE)

  def test_full_brake(self):
    self.assertEqual(600, self._control(-3.5, 20., 200)["ES_Brake"]["Brake_Pressure"])

  def test_camera_faults_and_cancels(self):
    for camera_bits in range(8):
      self._camera(distance={"Signal1": 2, "Signal2": camera_bits, "Cruise_Fault": 1})
      msg = self._control(0., 5.)["ES_Distance"]
      self.assertEqual((1, camera_bits & 1, 0), (msg["Signal1"], msg["Signal2"], msg["Cruise_Fault"]))

  def test_stock_aeb(self):
    self._control(1., 10., 100)
    # logged from a 2019 Outback: pre-charge, warning, braking, full braking
    for dat, cruise, fcw, aeb in (("1400c000000007db", 0, False, False), ("1400c108000000dd", 1, True, False),
                                  ("ef03990800000497", 1, True, True), ("57049d0a00000002", 1, True, True),
                                  ("000004020000040a", 0, False, False)):
      self._camera()
      self.assertGreater(self._control(1., 10., 10)["ES_Distance"]["Cruise_Throttle"], THROTTLE_INACTIVE)
      self._camera(cruise)
      self._update([CanData(0x160, bytes.fromhex(dat), 2)])
      self.assertEqual((fcw, aeb), (self.CI.CS.out.stockFcw, self.CI.CS.out.stockAeb))
      self.assertEqual(THROTTLE_MIN, self._control(1., 10.)["ES_Distance"]["Cruise_Throttle"])
    # the warning alone closes the throttle too, but openpilot can still brake
    self._camera(PCB_Warning=1, PCB_Warning_2=1)
    self.assertEqual(THROTTLE_MIN, self._control(1., 10., 10)["ES_Distance"]["Cruise_Throttle"])
    brake = self._control(-2., 10., 200)["ES_Brake"]
    self.assertGreater(brake["Brake_Pressure"], 100)
    self.assertFalse(self.CI.CC.long.stock_aeb)
    # and then carries the warning, never the braking stage
    self.assertEqual((1, 1), (brake["PCB_Warning"], brake["PCB_Warning_2"]))
    self._camera(PCB_Braking=1, PCB_Full=1, PCB_Full_2=1)
    brake = self._control(-2., 10., 10)["ES_Brake"]
    self.assertEqual(0, sum(brake[s] for s in brake if s.startswith("PCB")))
    # not for its ACC braking
    self._camera()
    self._control(1., 10., 200)
    self._camera(Brake_Pressure=600, Cruise_Brake_Active=1)
    self.assertGreater(self._control(1., 10., 10)["ES_Distance"]["Cruise_Throttle"], THROTTLE_INACTIVE)

  def test_messages_match_stock(self):
    # frames from a 2019 Outback, rebuilt from their parsed values
    parser = CANParser(DBC[self.CAR][Bus.pt], [("ES_Brake", 20), ("ES_Distance", 20), ("ES_Status", 20), ("Brake_Type", 50), ("Throttle", 100),
                                                    ("ES_DashStatus", 20)], 2)

    def parse(name, addr, dat):
      parser.update([(0, [CanData(addr, bytes.fromhex(dat), 2)])])
      return dict(parser.vl[name])

    for dat in ("0000000000000404", "0500c000000003c8", "fa01d000000002cd"):
      v = parse("ES_Brake", 0x160, dat)
      long = SimpleNamespace(brake=v["Brake_Pressure"], brake_lamp=v["Cruise_Brake_Lights"])
      self.assertEqual(dat, subarucan.create_preglobal_es_brake(self.packer, v, v["Cruise_Activated"], long)[1].hex())
    for dat in ("1a2780ff000000c0", "d73081ff003000b7", "2823e39b00400009"):
      v = parse("ES_Distance", 0x161, dat)
      long = SimpleNamespace(throttle=v["Cruise_Throttle"], brake=v["Cruise_Brake_Active"])
      self.assertEqual(dat, subarucan.create_preglobal_es_distance(self.packer, v["Cruise_Button"], v, long)[1].hex())
    for dat in ("0000000004000400", "00037f0489000300", "0002de05e7000200"):
      v = parse("ES_Status", 0x162, dat)
      long = SimpleNamespace(rpm=v["Cruise_RPM"], brake=v["Brake"])
      self.assertEqual(dat, subarucan.create_preglobal_es_status(self.packer, v, v["Cruise_Activated"], long)[1].hex())
    for dat in ("0005c00f4023df", "8005c00f142788", "8005e00f6427b7", "0005e00f006773"):
      v = parse("Brake_Type", 0xD3, dat)
      camera = {"Cruise_Brake_Active": v["Brake_Cruise_On"], "Cruise_Brake_Lights": 0}
      self.assertEqual(dat, subarucan.create_preglobal_brake_type(self.packer, v, camera)[1].hex())
    for dat in ("0041f003100b16a0", "1344f503100b17a0", "2148fd0310211720"):
      v = parse("Throttle", 0x140, dat)
      self.assertEqual(dat, subarucan.create_preglobal_throttle(self.packer, v, 0)[1].hex())
      # the driver's own pedal always wins over the gas tap
      self.assertEqual(int(dat[:2], 16) or 5, subarucan.create_preglobal_throttle(self.packer, v, 5)[1][0])
    for dat in ("00002319a4000a00", "0000231404000f00", "ffffffffffffffff"):
      v = parse("ES_DashStatus", 0x166, dat)
      self.assertEqual(dat, subarucan.create_preglobal_es_dashstatus(self.packer, v, v["Cruise_Set_Speed"], v["Cruise_Activated_Dash"])[1].hex())

  def test_relay_to_camera(self):
    # every message once and in order, whatever the timing, carrying the camera's own brake request
    self._control(0., 0., 5)
    self._camera(Cruise_Brake_Active=1, Cruise_Brake_Lights=1)
    sent: dict[int, list[bytes]] = {0xD3: [], 0x140: []}
    CC = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=1.)).as_reader()
    counter = 0
    for frame in range(100):
      msgs = []
      for _ in range((1, 0, 2, 1)[frame % 4]):
        counter += 1
        msgs += [self._msg("Brake_Type", 0, {"COUNTER": counter % 256}), self._msg("Throttle", 0, {"COUNTER": counter % 16})]
      self._update(msgs)
      self.CI.CS.out.standstill = True
      for _ in range(2):
        for addr, dat, bus in self.CI.apply(CC, structs.CarControlSP(), self.now)[1]:
          if bus == 2:
            sent[addr].append(dat)
    self.assertEqual([i % 256 for i in range(1, counter + 1)], [dat[6] for dat in sent[0xD3]])
    self.assertEqual([i % 16 for i in range(1, counter + 1)], [dat[1] & 0xF for dat in sent[0x140]])
    self.assertTrue(all(dat[5] & 0x04 and dat[2] & 0x20 for dat in sent[0xD3]))
    self.assertTrue(all(int.from_bytes(dat, "little").bit_count() % 2 for dat in sent[0xD3] + sent[0x140]))
    # at the camera's standstill hold, tap the gas so it lets go
    self.assertEqual({0, 5}, {dat[0] for dat in sent[0x140]})


class TestSubaruPreglobalEyeSightCruiseOff(unittest.TestCase):
  """The camera is told that cruise is off, while openpilot controls the speed"""
  CAR = CAR.SUBARU_OUTBACK_PREGLOBAL_2018
  # from a 2019 Outback, engaged
  CRUISE_ON = "08015b5988a80340"

  def _interface(self, toggle="1", alpha_long=True):
    CI = interfaces[self.CAR]
    fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.engine, fwVersion=LONG_TUNE[self.CAR][0].engine_fw[0])]
    CP = CI.get_params(self.CAR, gen_empty_fingerprint(), fw, alpha_long=alpha_long, is_release=False, docs=False)
    CP_SP = CI.get_params_sp(CP, self.CAR, gen_empty_fingerprint(), fw, alpha_long=alpha_long, is_release_sp=False, docs=False)
    setup_interfaces(CI, CP, CP_SP, [{"SubaruEyeSightCruiseOff": toggle}])
    self.packer = CANPacker(DBC[self.CAR][Bus.pt])
    self.now = 0
    car = CI(CP, CP_SP)
    self._update(car, [])
    return car

  def _update(self, car, msgs):
    self.now += 10_000_000
    return car.update([(self.now, [m if isinstance(m, CanData) else CanData(*self.packer.make_can_msg(*m)) for m in msgs])])[0]

  def _apply(self, car, enabled=True, **out):
    for name, value in out.items():
      setattr(car.CS.out, name, value)
    CC = structs.CarControl(enabled=enabled, longActive=enabled, actuators=structs.CarControl.Actuators(accel=1.)).as_reader()
    return car.apply(CC, structs.CarControlSP(), self.now)[1]

  def test_toggle(self):
    for toggle, alpha_long, expected in (("0", True, False), ("1", False, False), ("1", True, True)):
      car = self._interface(toggle, alpha_long)
      self.assertEqual(expected, car.CS.eyesight_cruise_off)
      self.assertEqual(expected, bool(car.CP_SP.safetyParam & SubaruSafetyFlagsSP.EYESIGHT_CRUISE_OFF))
      self._update(car, [CanData(0x144, bytes.fromhex(self.CRUISE_ON), 0)])
      self.assertEqual(expected, 0x144 in [addr for addr, _, _ in self._apply(car)])

  def test_cruise_control_copy(self):
    # each message once and in order, with only Cruise_Activated and the parity changed
    car = self._interface()
    expected, sent = [], []
    n = 0
    for frame in range(100):
      msgs = []
      for _ in range((1, 0, 2, 1)[frame % 4]):
        n += 1
        # bytes 2-5 change all the time, everything else is random
        dat = bytearray(hashlib.sha256(bytes([n])).digest()[:8])
        dat = subarucan.preglobal_odd_parity(dat, 8)
        msgs.append(CanData(0x144, dat, 0))
        off = bytearray(dat)
        if off[6] & 0x02:
          off[6] ^= 0x02
          off[1] ^= 0x01
        expected.append(bytes(off))
      ret = self._update(car, msgs)
      if msgs:
        self.assertEqual(bool(msgs[-1].dat[6] & 0x02), ret.cruiseState.enabled)  # openpilot uses the real one
      for _ in range(2):
        sent += [dat for addr, dat, bus in self._apply(car) if addr == 0x144 and bus == 2]
    self.assertEqual(expected, sent)

  def test_dash(self):
    # the dash shows cruise as it really is, with openpilot's set speed
    car = self._interface()
    camera = bytes.fromhex("0000211904000a00")
    for cruise in (0, 1, 0):
      self._update(car, [("CruiseControl", 0, {"Cruise_On": 1, "Cruise_Activated": cruise}), ("Dash_State2", 0, {"UNITS": 1}),
                         ("Engine_Temp", 0, {"Saved_Speed": 45}), CanData(0x166, camera, 2)])
      sent = [dat for addr, dat, _ in self._apply(car, enabled=bool(cruise)) if addr == 0x166]
      self.assertEqual([bytes([0, 0, 0x21 | cruise << 1, 45, *camera[4:]])], sent)
      camera = camera[:4] + bytes([camera[4] + 0x20]) + camera[5:]

  def test_set_speed_from_car(self):
    for toggle, expected in (("0", 30), ("1", 45)):
      car = self._interface(toggle)
      for _ in range(2):
        ret = self._update(car, [("CruiseControl", 0, {"Cruise_On": 1, "Cruise_Activated": 1}), ("Dash_State2", 0, {"UNITS": 1}),
                                 ("Engine_Temp", 0, {"Saved_Speed": 45}), ("ES_DashStatus", 2, {"Cruise_Set_Speed": 30})])
      self.assertAlmostEqual(expected * CV.MPH_TO_MS, ret.cruiseState.speed, places=4)

  def test_camera_cancel_request(self):
    # its cancel request never reaches the car, also in the frames between cruise and openpilot engaging
    for toggle, expected in (("0", 3), ("1", 1)):
      car = self._interface(toggle)
      self._update(car, [("ES_Distance", 2, {"Signal2": 3})])
      parser = CANParser(DBC[self.CAR][Bus.pt], [("ES_Distance", 20)], 0)
      parser.update([(self.now, [CanData(*msg) for msg in self._apply(car, enabled=False)])])
      self.assertEqual(expected, parser.vl["ES_Distance"]["Signal2"])

  def test_precharge_and_gas_tap(self):
    # Cruise_Brake_Active is the camera's ACC braking or standstill hold, unless it believes cruise is off
    for toggle, precharge in (("0", False), ("1", True)):
      car = self._interface(toggle)
      for _ in range(2):
        self._update(car, [("CruiseControl", 0, {"Cruise_On": 1, "Cruise_Activated": 1}), ("ES_Brake", 2, {"Cruise_Brake_Active": 1})])
      self.assertEqual(precharge, preglobal_aeb_event(car.CS))
      for _ in range(20):
        car.CC.long.update_gas_tap(structs.CarControl(longActive=True), SimpleNamespace(
          out=SimpleNamespace(standstill=True), es_brake_msg=car.CS.es_brake_msg, eyesight_cruise_off=car.CS.eyesight_cruise_off))
        car.CC.long.throttle_sent, car.CC.long.brake_sent = 2500, 0
      self.assertEqual(0 if precharge else 5, car.CC.long.gas_tap)


class TestSubaruSteeringFault(unittest.TestCase):
  def test_second_fault_bit(self):
    for candidate in (CAR.SUBARU_OUTBACK_PREGLOBAL_2018, CAR.SUBARU_OUTBACK_PREGLOBAL, CAR.SUBARU_LEGACY_PREGLOBAL):
      # as logged on a 2019 Outback just before and just after the bit came on
      for dat, fault in (("4900b827fbf4f320", False), ("4b00b457037bf020", candidate == CAR.SUBARU_OUTBACK_PREGLOBAL_2018)):
        CarInterface = interfaces[candidate]
        fingerprint = gen_empty_fingerprint()
        CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=False, is_release=False, docs=False)
        CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=False, is_release_sp=False, docs=False)
        CI = CarInterface(CP, CP_SP)
        CI.update([(0, [])])  # the parser adds messages on first read
        ret = CI.update([(10_000_000, [CanData(0x371, bytes.fromhex(dat), 0)])])[0]
        self.assertEqual(fault, ret.steerFaultPermanent, (candidate, dat))


class TestSubaruPreglobalWheelSpeed(unittest.TestCase):
  def test_matches_car_speed(self):
    # Brake_Pedal and Wheel_Speeds from a 2019 Outback at a steady 57 mph. The car's own speed was within 0.4% of GPS.
    msgs = [CanData(0xD1, bytes.fromhex("54060084"), 0), CanData(0xD4, bytes.fromhex("5406570655065306"), 0)]
    for dbc in ("subaru_outback_2015_generated", "subaru_outback_2019_generated", "subaru_forester_2017_generated"):
      cp = CANParser(dbc, [("Brake_Pedal", 50), ("Wheel_Speeds", 50)], 0)
      cp.update([(1, msgs)])
      for wheel in ("FL", "FR", "RL", "RR"):
        with self.subTest(dbc=dbc, wheel=wheel):
          self.assertAlmostEqual(91.1, cp.vl["Brake_Pedal"]["Speed"], delta=0.1)
          self.assertAlmostEqual(cp.vl["Brake_Pedal"]["Speed"], cp.vl["Wheel_Speeds"][wheel], delta=0.5)


class TestSubaruSteeringTorqueLimit(unittest.TestCase):
  def test_safety_allows_the_same_torque(self):
    for candidate in CAR:
      CP = interfaces[candidate].get_params(candidate, gen_empty_fingerprint(), [], alpha_long=False, is_release=False, docs=False)
      higher = candidate == CAR.SUBARU_OUTBACK_PREGLOBAL_2018
      self.assertEqual(higher, CarControllerParams(CP).STEER_MAX == 2243, candidate)
      if CP.flags & SubaruFlags.PREGLOBAL:
        self.assertEqual(higher, bool(CP.safetyConfigs[0].safetyParam & SubaruSafetyFlags.PREGLOBAL_OUTBACK_2018_TORQUE), candidate)
