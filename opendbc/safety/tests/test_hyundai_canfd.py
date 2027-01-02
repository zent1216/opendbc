#!/usr/bin/env python3
from opendbc.testing import parameterized_class
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags, Buttons
RES_BTN = Buttons.RES_ACCEL
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.hyundai_common as hyundai_common
from opendbc.safety.tests.hyundai_common import HyundaiButtonBase, HyundaiLongitudinalBase

# All combinations of radar/camera-SCC and gas/hybrid/EV cars
ALL_GAS_EV_HYBRID_COMBOS = [
  # Radar SCC
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": 0},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS},
  # Camera SCC
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.CAMERA_SCC},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS | HyundaiSafetyFlags.CAMERA_SCC},
]


class TestHyundaiCanfdBase(HyundaiButtonBase, common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  JUNPILOT_SET_ALLOWED = True

  DBC = "hyundai_canfd_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0]]
  STANDSTILL_THRESHOLD = 12  # 0.375 kph
  FWD_BLACKLISTED_ADDRS = {2: [0x50, 0x2a4]}

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [270]

  MAX_RT_DELTA = 112

  DRIVER_TORQUE_ALLOWANCE = 250
  DRIVER_TORQUE_FACTOR = 2

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 89
  MAX_INVALID_STEERING_FRAMES = 2

  PT_BUS = 0
  SCC_BUS = 2
  STEER_BUS = 0
  STEER_MSG = ""
  GAS_MSG = ("", "")
  BUTTONS_TX_BUS = 1

  def _torque_driver_msg(self, torque):
    values = {"MDPS_StrTqSnsrVal": torque}
    return self.packer.make_can_msg_safety("MDPS", self.PT_BUS, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"StrTqReqVal": torque, "ActToiSta": steer_req}
    return self.packer.make_can_msg_safety(self.STEER_MSG, self.STEER_BUS, values)

  def _speed_msg(self, speed):
    values = {f"WHL_Spd{pos}Val": speed * 0.03125 for pos in ("FL", "FR", "RL", "RR")}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"DriverBraking": brake}
    return self.packer.make_can_msg_safety("TCS", self.PT_BUS, values)

  def _user_gas_msg(self, gas):
    values = {self.GAS_MSG[1]: gas}
    return self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"ACCMode": 1 if enable else 0}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, values)

  def _button_msg(self, buttons, main_button=0, bus=None):
    if bus is None:
      bus = self.PT_BUS
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", bus, values)

  def test_other_gas_msgs_ignored(self):
    # the gas messages share one RX slot, but only the configured one is parsed
    for msg, sig in (("ACCELERATOR", "ACCELERATOR_PEDAL"), ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"),
                     ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED")):
      if msg != self.GAS_MSG[0]:
        self._reset_safety_hooks()
        self.assertTrue(self._rx(self.packer.make_can_msg_safety(msg, self.PT_BUS, {sig: 1})))
        self.assertFalse(self.safety.get_gas_pressed_prev())

  def test_cruise_engaged_prev(self):
    super().test_cruise_engaged_prev()
    # driver override is engaged
    self._rx(self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, {"ACCMode": 2}))
    self.assertTrue(self.safety.get_cruise_engaged_prev())


class TestHyundaiCanfdLFASteeringBase(TestHyundaiCanfdBase):

  TX_MSGS = [[0x12A, 0], [0x1A0, 1], [0x1CF, 0], [0x1E0, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0)}  # LFA, LFAHDA_CLUSTER
  FWD_BLACKLISTED_ADDRS = {2: [0x12A, 0x1E0]}

  STEER_MSG = "LFA"
  BUTTONS_TX_BUS = 2
  EXTRA_SAFETY_PARAM: int

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ in ("TestHyundaiCanfdLFASteering", "TestHyundaiCanfdLFASteeringAltButtons"):
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return self.EXTRA_SAFETY_PARAM


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteering(TestHyundaiCanfdLFASteeringBase):
  pass


class TestHyundaiCanfdLFASteeringAltButtonsBase(TestHyundaiCanfdLFASteeringBase):

  EXTRA_SAFETY_PARAM: int

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.EXTRA_SAFETY_PARAM

  def _button_msg(self, buttons, main_button=0, bus=1):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _acc_cancel_msg(self, cancel, accel_raw=0, accel_val=0):
    values = {"ACCMode": 4 if cancel else 0, "aReqRaw": accel_raw, "aReqValue": accel_val}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_button_sends(self):
    """
      No button send allowed with alt buttons.
    """
    for enabled in (True, False):
      for btn in range(8):
        self.safety.set_controls_allowed(enabled)
        self.assertFalse(self._tx(self._button_msg(btn)))

  def test_acc_cancel(self):
    # FIXME: the CANFD_ALT_BUTTONS cars are the only ones that use SCC_CONTROL to cancel, why can't we use buttons?
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      self.assertTrue(self._tx(self._acc_cancel_msg(True)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_raw=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_val=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(False)))


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringAltButtons(TestHyundaiCanfdLFASteeringAltButtonsBase):
  pass


class TestHyundaiCanfdLKASteeringEV(TestHyundaiCanfdBase):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x50, 0x2a4)}  # LKAS, CAM_0x2A4
  FWD_BLACKLISTED_ADDRS = {2: [0x50, 0x2a4]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")


# TODO: Handle ICE and HEV configurations once we see cars that use the new messages
class TestHyundaiCanfdLKASteeringAltEV(TestHyundaiCanfdBase):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT

  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x110, 0x362)}  # LKAS_ALT, CAM_0x362
  FWD_BLACKLISTED_ADDRS = {2: [0x110, 0x362]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS_ALT"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")


class TestHyundaiCanfdLKASteeringLongEV(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdLKASteeringEV):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.EV_GAS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0], [0x51, 0], [0x730, 1], [0x12a, 1], [0x160, 1],
             [0x1e0, 1], [0x1a0, 1], [0x1ea, 1], [0x200, 1], [0x345, 1], [0x1da, 1]]

  RELAY_MALFUNCTION_ADDRS = {0: (0x50, 0x2a4), 1: (0x1a0,)}  # LKAS, CAM_0x2A4, SCC_CONTROL

  DISABLED_ECU_UDS_MSG = (0x730, 1)

  STEER_MSG = "LFA"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
  STEER_BUS = 1

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", 1, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))


# Tests longitudinal for ICE, hybrid, EV cars with LFA steering
class TestHyundaiCanfdLFASteeringLongBase(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdLFASteeringBase):

  FWD_BLACKLISTED_ADDRS = {2: [0x12a, 0x1e0, 0x1a0, 0x160]}

  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x1a0, 0x160)}  # LFA, LFAHDA_CLUSTER, SCC_CONTROL, ADRV_0x160

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | self.EXTRA_SAFETY_PARAM

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", 0, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_tester_present_allowed(self, ecu_disable: bool = True):
    super().test_tester_present_allowed(ecu_disable=not self.EXTRA_SAFETY_PARAM & HyundaiSafetyFlags.CAMERA_SCC)


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLong(TestHyundaiCanfdLFASteeringLongBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLong":
      raise unittest.SkipTest


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLongAltButtons(TestHyundaiCanfdLFASteeringLongBase, TestHyundaiCanfdLFASteeringAltButtonsBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLongAltButtons":
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.EXTRA_SAFETY_PARAM

  def test_acc_cancel(self):
    # Alt buttons does not use SCC_CONTROL to cancel if longitudinal
    pass


if __name__ == "__main__":
  unittest.main()


class TestHyundaiCanfdJunpilotPV5(TestHyundaiCanfdLFASteeringAltButtonsBase):
  """junpilot: Kia PV5 (EV, camera SCC, alt buttons). ACCELERATOR counter steps by 2 on the real car."""
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
  SCC_BUS = 2
  EXTRA_SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.JUNPILOT_PV5
  TX_MSGS = [[0x12A, 0], [0x1A0, 1], [0x1CF, 0], [0x1E0, 0], [0xCB, 0], [0x10B, 2], [0xEA, 2], [0x161, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0xCB, 0x161), 2: (0xEA,)}  # LFA, LFAHDA_CLUSTER, LFA_ALT (angle), MDPS to camera
  FWD_BLACKLISTED_ADDRS = {2: [0x12A, 0x1E0, 0xCB, 0x161], 0: [0xEA]}

  def test_pv5_accelerator_counter_step_2(self):
    self.safety.set_controls_allowed(True)
    for i in range(40):
      msg = self.packer.make_can_msg_safety("ACCELERATOR", self.PT_BUS, {"COUNTER": (i * 2) & 0xff, "ACCELERATOR_PEDAL": 0})
      self.assertTrue(self._rx(msg))

  # junpilot: on PV5, stock cruise engaging also starts lateral-only mode, which survives cruise cancel/brake.
  # The generic tests below assume cruise off always ends controls, so they are replaced with PV5 behavior.
  def test_enable_control_allowed_from_cruise(self):
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pv5_btn_msg(RES_BTN))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_junpilot_lat_allowed())
    self._rx(self._pcm_status_msg(False))
    self.assertTrue(self.safety.get_controls_allowed())  # steering kept after cruise cancel

  def test_sampling_cruise_buttons(self):
    self._rx(self._pcm_status_msg(False))
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())  # no recent button press -> not allowed
    self.assertFalse(self.safety.get_junpilot_lat_allowed())

  def _lfa_msg(self, pressed):
    dat = bytearray(16)
    dat[10] = 0x80 if pressed else 0
    return libsafety_py.make_CANPacket(0x10b, self.PT_BUS, bytes(dat))

  def test_pv5_lfa_button_lateral_only(self):
    self.safety.set_controls_allowed(False)
    self.assertFalse(self.safety.get_junpilot_lat_allowed())
    self.assertFalse(self._tx(self._torque_cmd_msg(10, steer_req=1)))
    self._rx(self._lfa_msg(True))
    self._rx(self._lfa_msg(False))
    self.assertTrue(self.safety.get_junpilot_lat_allowed())
    self.assertTrue(self.safety.get_controls_allowed())  # openpilot sees it as engaged (no controls mismatch)
    self.assertTrue(self._tx(self._torque_cmd_msg(0, steer_req=1)))
    # brake does not end lateral-only
    self._rx(self._user_brake_msg(True))
    self._rx(self._user_brake_msg(False))
    self.assertTrue(self.safety.get_junpilot_lat_allowed())
    self.assertTrue(self.safety.get_controls_allowed())

  def test_pv5_lateral_only_heartbeat_timeout(self):
    # lateral-only re-allows controls on every valid rx message; that must NOT reset the heartbeat mismatches,
    # otherwise lateral-only would never time out when openpilot is not engaged
    for engaged in (True, False):
      self.safety.set_controls_allowed(False)
      self.safety.set_junpilot_lat_allowed(False)
      self.safety.safety_heartbeat(engaged)
      self._rx(self._lfa_msg(True))
      self._rx(self._lfa_msg(False))
      self.assertTrue(self.safety.get_junpilot_lat_allowed())
      for _ in range(5):
        self._rx(self._lfa_msg(False))
        self.safety.safety_heartbeat_check()
      self.assertEqual(engaged, self.safety.get_junpilot_lat_allowed(), engaged)
      self._rx(self._lfa_msg(False))
      self.assertEqual(engaged, self.safety.get_controls_allowed(), engaged)

  def _pv5_btn_msg(self, btn):
    dat = bytearray(16)
    dat[10] = btn & 0xF
    return libsafety_py.make_CANPacket(0x10b, self.PT_BUS, bytes(dat))

  def test_pv5_cruise_buttons_from_0x10b(self):
    for btn, allowed in ((0, False), (3, False), (1, True), (2, True), (8, True)):
      self.safety.set_controls_allowed(False)
      self.safety.set_junpilot_lat_allowed(False)
      for _ in range(10):
        self._rx(self._pv5_btn_msg(0))
      self._rx(self._pcm_status_msg(False))
      self._rx(self._pv5_btn_msg(btn))
      self._rx(self._pcm_status_msg(True))
      self.assertEqual(allowed, self.safety.get_controls_allowed(), btn)

  def test_pv5_button_sends(self):
    def btn_tx(btn, lfa=False):
      dat = bytearray(16)
      dat[10] = (btn & 0xF) | (0x80 if lfa else 0)
      return self._tx(libsafety_py.make_CANPacket(0x10b, 2, bytes(dat)))

    for cruise in (False, True):
      for allowed in (False, True):
        self.safety.set_junpilot_lat_allowed(False)
        self._rx(self._pcm_status_msg(cruise))
        self.safety.set_controls_allowed(allowed)
        for btn in range(16):
          expected = cruise and allowed and btn in (1, 2, 3)
          self.assertEqual(expected, btn_tx(btn), (cruise, allowed, btn))
          self.assertFalse(btn_tx(btn, lfa=True))

  # ---- junpilot: angle steering (LFA_ALT 0xCB) ----
  def _speed_msg_pv5(self, kph):
    self.__class__.cnt_whl = (getattr(self.__class__, "cnt_whl", 0) + 1) % 256
    values = {f"WHL_Spd{w}Val": kph for w in ("FL", "FR", "RL", "RR")}
    values["COUNTER"] = self.cnt_whl
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _angle_meas_msg(self, deg):
    self.__class__.cnt_angle_meas = (getattr(self.__class__, "cnt_angle_meas", 0) + 1) % 256
    return self.packer.make_can_msg_safety("STEERING_SENSORS", self.PT_BUS, {"STEERING_ANGLE": deg, "COUNTER": self.cnt_angle_meas})

  def _lfa_alt_msg(self, deg, active):
    return self.packer.make_can_msg_safety("LFA_ALT", 0, {"ADAS_ActvACISta": 0, "ADAS_ActvACILvl2Sta": 2 if active else 1,
                                                          "ADAS_StrAnglReqVal": deg, "ADAS_ACIAnglTqRedcGainVal": 0.9 if active else 0})

  def _set_meas(self, deg):
    for _ in range(6):
      self._rx(self._angle_meas_msg(deg))

  def test_pv5_angle_not_allowed_without_controls(self):
    self._rx(self._speed_msg_pv5(50))
    self._set_meas(0)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._lfa_alt_msg(0, True)))
    self.assertTrue(self._tx(self._lfa_alt_msg(0, False)))   # ready, at the measured angle
    self.assertFalse(self._tx(self._lfa_alt_msg(10, False)))  # inactive must follow the measured angle

  def test_pv5_angle_rate_and_accel_limits(self):
    for _ in range(6):
      self._rx(self._speed_msg_pv5(80))
    self._set_meas(0)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._lfa_alt_msg(0, True)))
    self.assertTrue(self._tx(self._lfa_alt_msg(0.1, True)))   # small step ok
    self.assertFalse(self._tx(self._lfa_alt_msg(10, True)))   # big jump at 80 km/h blocked
    self.safety.set_controls_allowed(True)
    self._set_meas(0)
    self.assertTrue(self._tx(self._lfa_alt_msg(0, True)))
    # ramp to a large angle at highway speed: lateral accel limit eventually blocks it
    ok = True
    deg = 0.0
    for _ in range(3000):
      deg += 0.05
      ok = self._tx(self._lfa_alt_msg(deg, True))
      if not ok:
        break
    self.assertFalse(ok)
    self.assertLess(deg, 30)

  def test_pv5_big_angle_only_at_low_speed(self):
    # (kph, largest angle that must pass, angle that must be blocked)
    for kph, good, bad in ((10, 139.9, 140.2), (20, 139.9, 140.2), (60, 20, 110)):
      for sign in (1, -1):
        self.setUp()
        for _ in range(6):
          self._rx(self._speed_msg_pv5(kph))
        self._set_meas(0)
        self.safety.set_controls_allowed(True)
        top = 0.
        for i in range(round(bad * 10) + 1):
          self.safety.set_timer(i * 10000)   # 100 Hz
          if not self._tx(self._lfa_alt_msg(sign * i / 10., True)):
            break
          top = i / 10.
        self.assertGreaterEqual(top, good, (kph, sign))
        self.assertLess(top, bad, (kph, sign))

  def test_pv5_inactive_angle_still_capped(self):
    for _ in range(6):
      self._rx(self._speed_msg_pv5(5))
    self._set_meas(160)
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._lfa_alt_msg(119.9, False)))
    self.assertFalse(self._tx(self._lfa_alt_msg(140, False)))

  def test_pv5_angle_bad_state_blocked(self):
    self._set_meas(0)
    self.safety.set_controls_allowed(True)
    for aci, lvl2 in ((1, 2), (0, 0), (0, 3), (5, 1)):
      msg = self.packer.make_can_msg_safety("LFA_ALT", 0, {"ADAS_ActvACISta": aci, "ADAS_ActvACILvl2Sta": lvl2, "ADAS_StrAnglReqVal": 0})
      self.assertFalse(self._tx(msg), (aci, lvl2))

  def test_pv5_lat_only_allows_angle(self):
    for _ in range(6):
      self._rx(self._speed_msg_pv5(50))
    self._set_meas(0)
    self.safety.set_controls_allowed(False)
    self._rx(self._lfa_msg(True))
    self._rx(self._lfa_msg(False))
    self.assertTrue(self._tx(self._lfa_alt_msg(0, True)))


class TestHyundaiCanfdJunpilotPV5Long(unittest.TestCase):
  """junpilot: PV5 with openpilot longitudinal. Our SCC_CONTROL replaces the camera's; the camera's own braking
  (stock AEB / ACC) may always pass through unchanged."""
  PARAM = (HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC |
           HyundaiSafetyFlags.CANFD_ALT_BUTTONS | HyundaiSafetyFlags.JUNPILOT_PV5)

  def setUp(self):
    self.packer = common.CANPackerSafety("hyundai_canfd_generated")
    self.safety = libsafety_py.libsafety
    self.assertEqual(0, self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, int(self.PARAM)))
    self.safety.init_tests()

  def _scc(self, bus, a_val, a_raw):
    return self.packer.make_can_msg_safety("SCC_CONTROL", bus, {"aReqValue": a_val, "aReqRaw": a_raw})

  def _tx(self, msg):
    return self.safety.safety_tx_hook(msg)

  def _btn(self, nibble=0, lfa=False):
    dat = bytearray(16)
    dat[10] = (nibble & 0xF) | (0x80 if lfa else 0)
    return libsafety_py.make_CANPacket(0x10b, 0, bytes(dat))

  def _press(self, nibble=0, lfa=False):
    self.safety.safety_rx_hook(self._btn(nibble, lfa))
    self.safety.safety_rx_hook(self._btn(0))

  def _brake(self, pressed):
    return self.packer.make_can_msg_safety("TCS", 0, {"DriverBraking": pressed})

  def test_gap_button_only(self):
    def btn_tx(btn, lfa=False):
      dat = bytearray(16)
      dat[10] = (btn & 0xF) | (0x80 if lfa else 0)
      return self._tx(libsafety_py.make_CANPacket(0x10b, 2, bytes(dat)))

    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      for btn in range(16):
        self.assertEqual(allowed and btn == 3, btn_tx(btn), (allowed, btn))
        self.assertFalse(btn_tx(btn, lfa=True))
    # not to the car side
    self.safety.set_controls_allowed(True)
    dat = bytearray(16)
    dat[10] = 3
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x10b, 0, bytes(dat))))

  def test_res_only_releases_camera_standstill_hold(self):
    """12/21: 카메라가 정차 유지(CRUISE_STANDSTILL)면 오파가 출발해도 계기판에 'RES 누르세요'가 남음.
    롱컨에서 RES는 카메라가 정차 유지일 때만, 오파 허용 중일 때만, 카메라 쪽으로만 통과"""
    def btn_tx(btn, bus=2, lfa=False):
      dat = bytearray(16)
      dat[10] = (btn & 0xF) | (0x80 if lfa else 0)
      return self._tx(libsafety_py.make_CANPacket(0x10b, bus, bytes(dat)))

    def cam(standstill):
      self.safety.safety_rx_hook(self.packer.make_can_msg_safety("SCC_CONTROL", 2, {"ACCMode": 1, "MainMode_ACC": 1,
                                                                                    "CRUISE_STANDSTILL": standstill}))

    for standstill in (0, 1):
      cam(standstill)
      for allowed in (False, True):
        self.safety.set_controls_allowed(allowed)
        for btn in range(16):
          expected = allowed and (btn == 3 or (btn == 1 and standstill == 1))
          self.assertEqual(expected, btn_tx(btn), (standstill, allowed, btn))
          self.assertFalse(btn_tx(btn, lfa=True), (standstill, allowed, btn))
        self.assertFalse(btn_tx(1, bus=0))
    # 정차 유지가 풀리면 다시 막힘
    self.safety.set_controls_allowed(True)
    cam(1)
    self.assertTrue(btn_tx(1))
    cam(0)
    self.assertFalse(btn_tx(1))

  def test_tx_msgs_and_relay(self):
    # camera's SCC_CONTROL is blocked from the car, ADRV_0x160 (AEB settings) is not
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x1a0))
    self.assertNotEqual(-1, self.safety.safety_fwd_hook(2, 0x160))
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x160, 0, bytes(16))))

  def test_own_accel_limits(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._scc(0, 0, 0)))
    self.assertFalse(self._tx(self._scc(0, -1.0, -1.0)))
    self._press(2)  # SET
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._scc(0, -1.0, -1.0)))
    self.assertTrue(self._tx(self._scc(0, 2.0, 2.0)))
    self.assertFalse(self._tx(self._scc(0, -5.0, -5.0)))
    self.assertFalse(self._tx(self._scc(0, 2.5, 2.5)))

  def test_camera_braking_passthrough(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      self.assertTrue(self.safety.safety_rx_hook(self._scc(2, -8.0, -7.5)))
      self.assertTrue(self._tx(self._scc(0, -8.0, -7.5)))   # exactly the camera's request: allowed
      self.assertFalse(self._tx(self._scc(0, -8.0, -7.4)))  # anything else beyond limits: blocked
      self.assertFalse(self._tx(self._scc(0, -9.0, -9.0)))
    # camera acceleration is never passed through beyond our limits
    self.safety.set_controls_allowed(False)
    self.safety.safety_rx_hook(self._scc(2, 1.0, 1.0))
    self.assertFalse(self._tx(self._scc(0, 1.0, 1.0)))

  def test_lfa_lateral_only_no_longitudinal(self):
    self._press(lfa=True)
    self.assertTrue(self.safety.get_controls_allowed())  # steering allowed
    self.assertTrue(self._tx(self._scc(0, 0, 0)))
    self.assertFalse(self._tx(self._scc(0, -1.0, -1.0)))  # but not acceleration
    self._press(1)  # RES starts longitudinal
    self.assertTrue(self._tx(self._scc(0, -1.0, -1.0)))

  def test_main_button_engages(self):
    # 크루즈(메인) 버튼을 떼면 바로 켜짐 (순정처럼)
    self.safety.set_controls_allowed(False)
    self.safety.safety_rx_hook(self._btn(8))
    self.assertFalse(self._tx(self._scc(0, -1.0, -1.0)))  # 누르고 있는 동안은 아직
    self.safety.safety_rx_hook(self._btn(0))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._scc(0, -1.0, -1.0)))

  def _cam_mode(self, mode):
    self.safety.safety_rx_hook(self.packer.make_can_msg_safety("SCC_CONTROL", 2, {"ACCMode": mode, "MainMode_ACC": 1}))

  def test_ok_button_resumes_only_from_pause(self):
    # 순정이 일시정지(4)일 때 일시정지/재개 버튼(4)을 누르고 떼면 순정처럼 다시 켜짐
    self.safety.set_controls_allowed(False)
    self._cam_mode(4)
    self.safety.safety_rx_hook(self._btn(4))
    self.assertFalse(self._tx(self._scc(0, -1.0, -1.0)))  # 누르고 있는 동안은 아직
    self.safety.safety_rx_hook(self._btn(0))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._scc(0, -1.0, -1.0)))

    # 켜져 있을 때(1) 일시정지/재개 버튼 = 일시정지: 떼도 다시 켜지지 않음
    self._cam_mode(1)
    self._press(4)
    self.assertFalse(self._tx(self._scc(0, 0.5, 0.5)))
    for mode in (0, 1, 2, 3):
      self.safety.init_tests()
      self.safety.set_junpilot_lat_allowed(False)
      self.safety.set_controls_allowed(False)
      self._cam_mode(mode)
      self._press(4)
      self.assertFalse(self.safety.get_controls_allowed(), mode)
      self.assertFalse(self._tx(self._scc(0, 0.5, 0.5)), mode)

  def test_ok_button_resume_blocked_while_braking(self):
    self.safety.set_controls_allowed(False)
    self._cam_mode(4)
    self.safety.safety_rx_hook(self._brake(1))
    self._press(4)
    self.assertFalse(self._tx(self._scc(0, 0.5, 0.5)))
    # 누른 뒤 상태가 바뀌어도(떼기 전에 순정이 켜짐) 누를 때 기준으로 판단
    self.safety.safety_rx_hook(self._brake(0))
    self._cam_mode(4)
    self.safety.safety_rx_hook(self._btn(4))
    self._cam_mode(1)
    self.safety.safety_rx_hook(self._btn(0))
    self.assertTrue(self._tx(self._scc(0, 0.5, 0.5)))

  def test_brake_keeps_steering_after_set(self):
    # SET으로 켠 뒤 브레이크: 가감속은 막히고 조향은 계속 허용 (openpilot은 조향만 모드)
    self.safety.set_controls_allowed(False)
    self._press(2)
    self.safety.safety_rx_hook(self._brake(1))
    self.safety.safety_rx_hook(self._brake(0))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._scc(0, 0.5, 0.5)))

  def test_brake_and_cancel_revoke_longitudinal(self):
    for revoke in ("brake", "cancel"):
      self.safety.init_tests()
      self._press(lfa=True)
      self._press(2)
      self.assertTrue(self._tx(self._scc(0, 0.5, 0.5)))
      if revoke == "brake":
        self.safety.safety_rx_hook(self._brake(1))
        self.safety.safety_rx_hook(self._brake(0))
      else:
        self._press(4)
      self.assertFalse(self._tx(self._scc(0, 0.5, 0.5)))
      self.assertTrue(self._tx(self._scc(0, 0, 0)))
