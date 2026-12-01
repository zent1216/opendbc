from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CanBus, hkg_can_fd_checksum
from opendbc.car.hyundai.junpilot_buttons import JunpilotGapSetter, GAP_INTERVAL, GAP_MAX_PRESSES
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.car import Bus

# 실차 PV5 0x10B 프레임 (버튼 없음)
REAL = bytes.fromhex("7d64e000000000000000002000000000")


def _parse(dat):
  p = CANParser(DBC[CAR.KIA_PV5][Bus.pt], [("CRUISE_BUTTONS_ALT2", 0)], 0)
  p.update([(1, [CanData(0x10b, dat, 0)])])
  return dict(p.vl["CRUISE_BUTTONS_ALT2"])


def test_real_frame_checksum_matches():
  assert hkg_can_fd_checksum(0x10b, None, bytearray(REAL)) == REAL[0] | (REAL[1] << 8)


def test_create_pv5_buttons_copies_and_sets_button():
  packer = CANPacker(DBC[CAR.KIA_PV5][Bus.pt])

  msg = hyundaicanfd.create_pv5_buttons(packer, CanBus(None, fingerprint={0: {}, 1: {}, 2: {}}), _parse(REAL), 0xe1, 3)
  addr, dat, bus = msg
  assert addr == 0x10b and bus == 2 and len(dat) == 16
  assert dat[10] & 0xF == 3 and not dat[10] & 0x80
  assert dat[10] & 0x70 == REAL[10] & 0x70  # 나머지 비트는 원래 값 그대로
  assert dat[2] == 0xe1
  assert hkg_can_fd_checksum(0x10b, None, bytearray(dat)) == dat[0] | (dat[1] << 8)
  assert dat[3:10] == REAL[3:10] and dat[11:] == REAL[11:]


def _run(g, frames, **kw):
  presses = 0
  for _ in range(frames):
    presses += g.update(**kw)
  return presses


def test_gap_setter():
  g = JunpilotGapSetter()
  assert _run(g, 50, want_gap=2, cur_gap=4, cruise_enabled=True, driver_gap_pressed=False) == 0  # 켜진 직후 1초 대기
  n = _run(g, int(5 * GAP_INTERVAL / 0.01), want_gap=2, cur_gap=4, cruise_enabled=True, driver_gap_pressed=False)
  assert 1 <= n <= GAP_MAX_PRESSES
  assert _run(g, 200, want_gap=2, cur_gap=2, cruise_enabled=True, driver_gap_pressed=False) == 0  # 맞으면 안 누름
  assert _run(g, 200, want_gap=0, cur_gap=4, cruise_enabled=True, driver_gap_pressed=False) == 0  # 0 = 그대로 두기


def test_gap_setter_stops_after_driver_touch():
  g = JunpilotGapSetter()
  g.update(want_gap=2, cur_gap=4, cruise_enabled=True, driver_gap_pressed=True)
  assert _run(g, 500, want_gap=2, cur_gap=4, cruise_enabled=True, driver_gap_pressed=False) == 0


def test_gap_setter_max_presses():
  g = JunpilotGapSetter()
  assert _run(g, 3000, want_gap=2, cur_gap=4, cruise_enabled=True, driver_gap_pressed=False) == GAP_MAX_PRESSES


def test_pv5_parser_accepts_counter_step_2():
  """실차 PV5 0x10B 카운터는 2씩 증가. 카운터 검사를 하면 CAN 오류(알 수 없는 차량 사양)가 난다."""
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.carstate import CarState
  CP = CarInterface.get_params("KIA_PV5", {b: {} for b in range(8)}, [], False, False, False)
  ps = CarState(CP).get_can_parsers(CP)
  pt = ps[Bus.pt]
  for i in range(40):
    dat = bytearray(REAL)
    dat[2] = (i * 2) & 0xff
    cs = hkg_can_fd_checksum(0x10b, None, dat)
    dat[0], dat[1] = cs & 0xff, cs >> 8
    pt.update([(int(1e9 + i * 4e7), [CanData(0x10b, bytes(dat), 0)])])
  assert pt.message_states[0x10b].counter_fail == 0


def test_pv5_angle_control_params():
  """각도 조향 차는 토크 튜닝을 쓰면 안 됨 (controlsd가 각도 제어기에 토크 파라미터를 넣다가 멈춘 적 있음)."""
  from opendbc.car import structs
  from opendbc.car.hyundai.interface import CarInterface
  CP = CarInterface.get_params("KIA_PV5", {b: {} for b in range(8)}, [], False, False, False)
  assert CP.steerControlType == structs.CarParams.SteerControlType.angle
  assert CP.lateralTuning.which() != "torque"


def test_mdps_to_camera_mirrors_camera_state():
  """오픈파일럿 조향 중 MDPS가 '각도 조향 중'을 보고하면 카메라가 차로 안전/차로 유지 보조 점검 오류를 띄움.
  카메라로 가는 MDPS는 카메라 자신의 요청 상태로 바꿔서 보내고, 나머지는 그대로."""
  real = bytes.fromhex("fb44ca0001410000de089911000000003913011000000000")
  dbc = DBC[CAR.KIA_PV5][Bus.pt]
  p = CANParser(dbc, [("MDPS", 0)], 0)
  p.update([(1, [CanData(0xea, real, 0)])])
  mdps = dict(p.vl["MDPS"])
  packer = CANPacker(dbc)
  CAN = CanBus(None, fingerprint={0: {}, 1: {}, 2: {}})
  # 카메라가 요청하지 않은 상태와 같으면 원본 바이트 그대로
  addr, dat, bus = hyundaicanfd.create_mdps_to_camera(packer, CAN, mdps, {"ADAS_ActvACISta": mdps["MDPS_ADASAciActvSta"],
                                                                        "ADAS_ActvACILvl2Sta": mdps["MDPS_ADASAciActvSta_Lv2"]})
  assert (addr, bus) == (0xea, CAN.CAM) and bytes(dat) == real
  # 오픈파일럿 조향 중(2) → 카메라 상태(1)로
  mdps["MDPS_ADASAciActvSta_Lv2"] = 2
  _, dat, _ = hyundaicanfd.create_mdps_to_camera(packer, CAN, mdps, {"ADAS_ActvACISta": 0, "ADAS_ActvACILvl2Sta": 1})
  p2 = CANParser(dbc, [("MDPS", 0)], 0)
  p2.update([(1, [CanData(0xea, bytes(dat), 0)])])
  assert p2.vl["MDPS"]["MDPS_ADASAciActvSta_Lv2"] == 1
  assert p2.can_valid


def test_gap_setter_follows_changed_target():
  g = JunpilotGapSetter()
  presses = 0
  for _ in range(int(3 / 0.01)):
    presses += g.update(3, 3, True, False)
  assert presses == 0
  for _ in range(int(3 / 0.01)):
    presses += g.update(1, 3, True, False)
  assert presses >= 4  # 원하는 단계가 바뀌면 다시 누르기 시작


def test_ccnc_display_shows_openpilot_lanes():
  real = bytes.fromhex("c1f796c000000000c404f0c00300004000000005000040423132030001000000")
  dbc = DBC[CAR.KIA_PV5][Bus.pt]
  p = CANParser(dbc, [("CCNC_0x161", 0)], 2)
  p.update([(1, [CanData(0x161, real, 2)])])
  v = dict(p.vl["CCNC_0x161"])
  packer = CANPacker(dbc)
  CAN = CanBus(None, fingerprint={0: {}, 1: {}, 2: {}})

  class Hud:
    leftLaneVisible = True
    rightLaneVisible = False
    leftLaneDepart = False
    rightLaneDepart = False
  # 조향 안 할 때는 LFA 아이콘만 끄고 나머지는 원본 그대로
  addr, dat, bus = hyundaicanfd.create_ccnc_display(packer, CAN, v, False, Hud, False, False, True)
  assert (addr, bus) == (0x161, CAN.ECAN) and v["LFA_ICON"] == 1
  p0 = CANParser(dbc, [("CCNC_0x161", 0)], 0)
  p0.update([(1, [CanData(0x161, bytes(dat), 0)])])
  out = dict(p0.vl["CCNC_0x161"])
  assert out.pop("LFA_ICON") == 0
  assert all(out[k] == v[k] for k in out if k != "CHECKSUM")
  _, dat, _ = hyundaicanfd.create_ccnc_display(packer, CAN, v, True, Hud, True, False, True)
  p2 = CANParser(dbc, [("CCNC_0x161", 0)], 0)
  p2.update([(1, [CanData(0x161, bytes(dat), 0)])])
  o = p2.vl["CCNC_0x161"]
  assert o["LFA_ICON"] == 2 and o["LANELINE_LEFT"] == 2 and o["LANELINE_RIGHT"] == 0 and o["LCA_LEFT_ARROW"] == 2
  # 순정 '핸들을 잡으세요' 경고와 소리는 오파 조향 중에도 그대로 (운전자 감시는 순정에 맡김)
  v2 = dict(v, ALERTS_2=1, SOUNDS_1=2, ALERTS_1=0)
  _, dat, _ = hyundaicanfd.create_ccnc_display(packer, CAN, v2, True, Hud, False, False, True)
  p2.update([(2, [CanData(0x161, bytes(dat), 0)])])
  assert p2.vl["CCNC_0x161"]["ALERTS_2"] == 1 and p2.vl["CCNC_0x161"]["SOUNDS_1"] == 2
  _, dat, _ = hyundaicanfd.create_ccnc_display(packer, CAN, v2, False, Hud, False, False, True)
  p2.update([(3, [CanData(0x161, bytes(dat), 0)])])
  assert p2.vl["CCNC_0x161"]["ALERTS_2"] == 1  # 오파가 조향 안 할 땐 순정 그대로


def test_lfahda_copy_keeps_stock_bits():
  """카메라 0x1E0을 그대로 복사하고 LFA 아이콘만 바꿈 (실차 값)."""
  dbc = DBC[CAR.KIA_PV5][Bus.pt]
  packer = CANPacker(dbc)
  CAN = CanBus(None, fingerprint={0: {}, 1: {}, 2: {}})
  real = bytes(packer.make_can_msg("LFAHDA_CLUSTER", 2, {"COUNTER": 0x4a, "NEW_SIGNAL_5": 1, "LFA_ICON": 2})[1])
  assert real[2:].hex() == "4a02000001000000000000000000"  # 실차 rlog 바이트와 같음
  p = CANParser(dbc, [("LFAHDA_CLUSTER", 0)], 2)
  p.update([(1, [CanData(0x1E0, real, 2)])])
  v = dict(p.vl["LFAHDA_CLUSTER"])
  _, on, _ = hyundaicanfd.create_lfahda_copy(packer, CAN, v, True)
  _, off, _ = hyundaicanfd.create_lfahda_copy(packer, CAN, v, False)
  assert bytes(on)[2:] == real[2:]           # 조향 중: 원본과 같음 (LFA 2)
  assert bytes(off)[2:5] == real[2:5] and bytes(off)[5] & 0x80 == 0 and bytes(off)[6] & 0x01 == 0  # 꺼짐: LFA 0


def test_pv5_acc_control_camera_brake_passthrough():
  """롱컨: 카메라가 오파보다 세게 서려면 카메라 값을 그대로 (정차 유지의 약한 제동은 제외)."""
  from types import SimpleNamespace as NS
  dbc = DBC[CAR.KIA_PV5][Bus.pt]
  packer = CANPacker(dbc)
  CAN = CanBus(None, fingerprint={0: {}, 1: {}, 2: {}})
  hud = NS(leadDistanceBars=2)
  cam = {"ACCMode": 1, "aReqValue": -6.0, "aReqRaw": -6.0, "CRUISE_STANDSTILL": 0, "VSetDis": 50}
  _, a, pt = hyundaicanfd.create_pv5_acc_control(packer, CAN, cam, 1, True, -0.5, -0.5, False, False, 50, hud)
  assert pt and a == -6.0
  # 오파가 더 세게 서려면 오파 값
  cam2 = {**cam, "aReqValue": -0.3, "aReqRaw": -0.3}
  _, a, pt = hyundaicanfd.create_pv5_acc_control(packer, CAN, cam2, 1, True, -1.0, -1.0, False, False, 50, hud)
  assert not pt and a == -1.0
  # 꺼져 있어도 센 카메라 제동은 통과, 약한 순정 크루즈 감속은 안 보냄
  _, a, pt = hyundaicanfd.create_pv5_acc_control(packer, CAN, cam, 1, False, 0.0, 0.0, False, False, 50, hud)
  assert pt
  weak = {**cam, "aReqValue": -0.3, "aReqRaw": -0.3}
  m, a, pt = hyundaicanfd.create_pv5_acc_control(packer, CAN, weak, 1, False, 0.0, 0.0, False, False, 50, hud)
  assert not pt and a == 0.0
  # 정차 유지(약한 제동)는 따르지 않음 → 오파 출발 가능
  hold = {**cam, "aReqValue": -0.5, "aReqRaw": -0.5, "CRUISE_STANDSTILL": 1}
  _, a, pt = hyundaicanfd.create_pv5_acc_control(packer, CAN, hold, 1, True, 0.0, 0.5, False, False, 50, hud)
  assert not pt and a > 0
  # 카메라가 정차 유지 상태로 남아 있어도, 오파가 달리는 중이면 계기판 '정차 유지(RES 누르세요)' 표시는 끔
  m, _, _ = hyundaicanfd.create_pv5_acc_control(packer, CAN, hold, 1, True, 0.0, 0.5, False, False, 50, hud)
  assert m[1][9] & 0x10 == 0
  # 오파도 정차 중이면 카메라 값 그대로
  m, _, _ = hyundaicanfd.create_pv5_acc_control(packer, CAN, hold, 1, True, 0.0, 0.0, True, False, 50, hud)
  assert m[1][9] & 0x10 == 0x10
