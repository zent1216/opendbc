import numpy as np
from opendbc.car import CanBusBase
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.hyundai.values import HyundaiFlags


class CanBus(CanBusBase):
  def __init__(self, CP, fingerprint=None, lka_steering=None) -> None:
    super().__init__(CP, fingerprint)

    if lka_steering is None:
      lka_steering = CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value if CP is not None else False

    # On the CAN-FD platforms, the LKAS camera is on both A-CAN and E-CAN. LKA steering cars
    # have a different harness than the LFA steering variants in order to split
    # a different bus, since the steering is done by different ECUs.
    self._a, self._e = 1, 0
    if lka_steering:
      self._a, self._e = 0, 1

    self._a += self.offset
    self._e += self.offset
    self._cam = 2 + self.offset

  @property
  def ECAN(self):
    return self._e

  @property
  def ACAN(self):
    return self._a

  @property
  def CAM(self):
    return self._cam


def create_steering_messages(packer, CP, CAN, enabled, lat_active, apply_torque):
  values = {
    "LKA_OptUsmSta": 2,
    "LKA_SysIndReq": 2 if enabled else 1,
    "StrTqReqVal": apply_torque,
    "LKA_SysWrn": 0,
    "ActToiSta": 1 if lat_active else 0,
    "LKA_UsmMod": 0,  # hide LKAS settings
    "LKA_RcgSta": 0,
    "Damping_Gain": 100,  # can potentially tuned for better perf [3, 200]
  }

  ret = []
  if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
    lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT else "LKAS"
    if CP.openpilotLongitudinalControl:
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))
    ret.append(packer.make_can_msg(lkas_msg, CAN.ACAN, values))
  else:
    ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))

  return ret


def create_suppress_lfa(packer, CAN, lfa_block_msg, lka_steering_alt):
  suppress_msg = "CAM_0x362" if lka_steering_alt else "CAM_0x2a4"
  msg_bytes = 32 if lka_steering_alt else 24

  values = {f"BYTE{i}": lfa_block_msg[f"BYTE{i}"] for i in range(3, msg_bytes) if i != 7}
  values["COUNTER"] = lfa_block_msg["COUNTER"]
  values["SET_ME_0"] = 0
  values["SET_ME_0_2"] = 0
  values["LEFT_LANE_LINE"] = 0
  values["RIGHT_LANE_LINE"] = 0
  return packer.make_can_msg(suppress_msg, CAN.ACAN, values)


def create_buttons(packer, CP, CAN, cnt, btn):
  values = {
    "COUNTER": cnt,
    "SET_ME_1": 1,
    "CRUISE_BUTTONS": btn,
  }

  bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else CAN.CAM
  return packer.make_can_msg("CRUISE_BUTTONS", bus, values)


def create_lfa_alt(packer, CAN, cam_msg, counter, lat_active, apply_angle, torque_gain):
  """준파일럿: 각도 조향 명령 (LFA_ALT 0xCB, PV5). 카메라가 보내던 값을 복사하고 조향 부분만 바꾼다.
  실차 rlog: 순정 카메라는 ADAS_ActvACILvl2Sta=2(조향 중), ADAS_StrAnglReqVal=조향 각도(실제 각도와 같은 부호),
  ADAS_ACIAnglTqRedcGainVal 원시값 234(운전자 조향 시 85)를 보냄."""
  values = {k: v for k, v in cam_msg.items() if k not in ("CHECKSUM", "COUNTER")}
  values["COUNTER"] = counter
  values["ADAS_ActvACISta"] = 0
  values["ADAS_ActvACILvl2Sta"] = 2 if lat_active else 1
  values["ADAS_StrAnglReqVal"] = apply_angle
  values["ADAS_ACIAnglTqRedcGainVal"] = (torque_gain if lat_active else 0) * 0.004
  return packer.make_can_msg("LFA_ALT", CAN.ECAN, values)


def create_mdps_to_camera(packer, CAN, mdps, cam_lfa_alt):
  """준파일럿: 조향장치(MDPS 0xEA)의 상태를 카메라로 전달하되, 각도 조향 상태는 카메라 자신의 요청 값으로 바꾼다.
  오픈파일럿이 조향 중이면 MDPS가 '각도 조향 중(2)'을 보고하는데, 카메라는 자기가 요청하지 않았으니
  고장(LKA_SysWrn=15, '차로 안전 시스템 점검')으로 판단함 (실차 rlog 확인). 나머지 값은 그대로 복사
  (실차 3000 프레임에서 다시 만든 바이트가 원본과 완전히 같음 확인)."""
  values = dict(mdps)
  values.pop("CHECKSUM", None)
  values["MDPS_ADASAciActvSta"] = cam_lfa_alt["ADAS_ActvACISta"]
  values["MDPS_ADASAciActvSta_Lv2"] = cam_lfa_alt["ADAS_ActvACILvl2Sta"]
  return packer.make_can_msg("MDPS", CAN.CAM, values)


HANDS_OFF_ALERTS = (1, 2, 3, 4, 5, 6, 10, 21, 22)  # CCNC 0x161 ALERTS_2: 핸들 잡으세요·주의 경고 단계 (3·4: 강한 단계, 실차 확인)


# 준파일럿: 계기판 테스트 (정차 중 옆 차선 칠하기 값 찾기). 번호 n → (신호, 값)
# 계기판 테스트 2차: 1차(옆 차선 칸·강조 값 하나씩)는 전부 안 보였음. 순정 로그에서 LANE_ZOOM이 늘 1(HIDDEN)이라
# 여러 차선 화면(ZOOM=0)을 켠 상태에서 조합으로 다시 시도. 항목: (화면에 보일 이름, 바꿀 값들)
_Z = {"LANE_ZOOM": 0}
CLUSTER_TEST_STEPS = (
  [("여러 차선 화면", dict(_Z)),
   ("여러 차선 + 왼쪽 칸", {**_Z, "LANE_LEFT": 1}),
   ("여러 차선 + 오른쪽 칸", {**_Z, "LANE_RIGHT": 1}),
   ("여러 차선 + 양쪽 칸", {**_Z, "LANE_LEFT": 1, "LANE_RIGHT": 1})] +
  [(f"왼쪽 칸 강조 {v}", {**_Z, "LANE_LEFT": 1, "LANE_HIGHLIGHT": v, "LANE_HIGHLIGHT_DISTANCE": 30.0}) for v in range(1, 6)] +
  [(f"오른쪽 칸 강조 {v}", {**_Z, "LANE_RIGHT": 1, "LANE_HIGHLIGHT": v, "LANE_HIGHLIGHT_DISTANCE": 30.0}) for v in range(1, 6)] +
  [(f"왼쪽 차로변경 아이콘 {v}", {**_Z, "LANE_LEFT": 1, "LCA_LEFT_ICON": v}) for v in range(1, 8)] +
  [(f"왼쪽 화살표 + 아이콘 {v}", {**_Z, "LANE_LEFT": 1, "LCA_LEFT_ARROW": 1, "LCA_LEFT_ICON": v}) for v in range(1, 4)] +
  [(f"왼쪽 사각지대 {v}", {**_Z, "LANE_LEFT": 1, "BCA_LEFT": v}) for v in (1, 2)] +
  [(f"왼쪽 차선 색 {v}", {**_Z, "LANELINE_LEFT": v}) for v in (3, 5, 6, 7, 9, 10, 11, 12)]
)


def create_ccnc_display(packer, CAN, ccnc, lat_active, hud, left_blinker, right_blinker, blink_on, test_step=0, engaged=None):
  """준파일럿: 계기판 표시(CCNC 0x161)에 오픈파일럿이 인식한 차선과 조향 상태를 반영.
  조향 중일 때만 차선 등을 바꾸고(꺼져 있으면 LFA 아이콘만 끔), 나머지(경고·소리·속도·앞차 등)는 카메라 값 그대로."""
  values = dict(ccnc)
  values.pop("CHECKSUM", None)
  # engaged: 오파 조향이 켜져 있음 (정차 중에는 잠시 핸들을 안 잡아도 켜진 상태). 아이콘·경고 숨김은 이걸로
  engaged = lat_active if engaged is None else engaged
  values["LFA_ICON"] = 2 if engaged else 0  # LFA(조향)를 끄면 아이콘도 끔 (카메라는 MDPS 상태를 보고 켜진 줄 앎)
  if engaged:
    # 순정 '핸들을 잡으세요'(핸즈오프)·주의 경고는 숨김: 오파 운전자 모니터링 카메라가 대신 감시함 (당근파일럿 방식)
    if values["ALERTS_2"] in HANDS_OFF_ALERTS:
      values["ALERTS_2"] = 0
      values["DAW_ICON"] = 0
    if values["ALERTS_1"] == 0:  # 다른 큰 경고가 없을 때만 경고음도 끔
      values["SOUNDS_1"] = 0
      values["SOUNDS_2"] = 0
      values["SOUNDS_4"] = 0
  if lat_active:
    values["LFA_ICON"] = 2
    values["CENTERLINE"] = 1
    for side, visible, depart in (("LEFT", hud.leftLaneVisible, hud.leftLaneDepart),
                                  ("RIGHT", hud.rightLaneVisible, hud.rightLaneDepart)):
      key = "LANELINE_" + side
      if depart:
        values[key] = 4 if blink_on else 1
      elif visible:
        values[key] = values[key] if values[key] not in (0, 1) else 2  # 카메라가 정한 선 종류가 있으면 유지
      else:
        values[key] = 0
    values["LCA_LEFT_ARROW"] = 2 if left_blinker else 0
    values["LCA_RIGHT_ARROW"] = 2 if right_blinker else 0
  if 0 < test_step <= len(CLUSTER_TEST_STEPS):
    values.update(CLUSTER_TEST_STEPS[test_step - 1][1])
  return packer.make_can_msg("CCNC_0x161", CAN.ECAN, values)


def create_pv5_buttons(packer, CAN, btn_msg, counter, btn):
  """준파일럿: PV5 CRUISE_BUTTONS_ALT2(0x10B)를 마지막으로 받은 값 그대로 복사해 버튼만 바꿔 카메라로 보낸다.
  체크섬은 packer가 계산 (실차 rlog 1500개 프레임으로 같은 체크섬 확인)."""
  values = {k: v for k, v in btn_msg.items() if k != "CHECKSUM"}
  values["COUNTER"] = counter % 256
  values["CRUISE_BUTTONS"] = btn
  values["LFA_BTN"] = 0
  return packer.make_can_msg("CRUISE_BUTTONS_ALT2", CAN.CAM, values)


def create_acc_cancel(packer, CP, CAN, cruise_info_copy):
  # CAN FD camera-based SCC requires additional signals to be preserved
  # verbatim from the previous SCC_CONTROL frame to avoid checksum or
  # state validation faults. Classic CAN SCC only validates a subset.
  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "NEW_SIGNAL_1",
      "MainMode_ACC",
      "ACCMode",
      "ZEROS_9",
      "CRUISE_STANDSTILL",
      "ZEROS_5",
      "DISTANCE_SETTING",
      "VSetDis",
    ]}
  else:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "ACCMode",
      "VSetDis",
      "CRUISE_STANDSTILL",
    ]}
  values.update({
    "ACCMode": 4,
    "aReqRaw": 0.0,
    "aReqValue": 0.0,
  })
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_lfahda_copy(packer, CAN, stock, lat_active):
  """준파일럿: 카메라의 LFAHDA_CLUSTER(0x1E0)를 그대로 쓰고 LFA 아이콘만 바꿈 (조향 중 초록, 아니면 끔)."""
  values = {k: v for k, v in stock.items() if k != "CHECKSUM"}
  values["LFA_ICON"] = 2 if lat_active else 0
  return packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)


def create_lfahda_cluster(packer, CAN, enabled):
  values = {
    "HDA_ICON": 1 if enabled else 0,
    "LFA_ICON": 2 if enabled else 0,
  }
  return packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)


def create_acc_control(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control):
  jerk = 5
  jn = jerk / 50
  if not enabled or gas_override:
    a_val, a_raw = 0, 0
  else:
    a_raw = accel
    a_val = np.clip(accel, accel_last - jn, accel_last + jn)

  values = {
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": 1,
    "StopReq": 1 if stopping else 0,
    "aReqValue": a_val,
    "aReqRaw": a_raw,
    "VSetDis": set_speed,
    "JerkLowerLimit": jerk if enabled else 1,
    "JerkUpperLimit": 3.0,

    "ACC_ObjDist": 1,
    "ObjValid": 0,
    "OBJ_STATUS": 2,
    "SET_ME_2": 0x4,
    "SET_ME_3": 0x3,
    "SET_ME_TMP_64": 0x64,
    "DISTANCE_SETTING": hud_control.leadDistanceBars,
  }

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


CAM_STRONG_BRAKE = -2.0  # m/s^2
# 롱컨 중 카메라(순정 크루즈) 감속을 대신 보내는 기준. 예전엔 -0.05만 돼도 넘겨서 주행 시간의 60~90%를 순정이 잡았음
# (오파 가속 ↔ 순정 미세 감속이 번갈아 나가 울컥거림, 앞차 간격도 순정 기준으로 멀어짐) → 확실히 서려 할 때만 넘김
CAM_PASS_BRAKE = -1.0      # 이보다 세게 서려 할 때만
CAM_PASS_MARGIN = 0.3      # 그리고 오파보다 이만큼 더 세게
CAM_PASS_RELEASE = -0.5    # 넘기는 중이면 카메라가 이보다 약해질 때까지 유지 (왔다 갔다 방지)


def create_pv5_acc_control(packer, CAN, cam, counter, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control,
                           passing=False):
  """준파일럿 PV5 롱컨: 카메라가 계산한 SCC_CONTROL을 복사해 가속·감속만 오파 값으로 바꿈.
  카메라가 오파보다 더 세게 서려고 하면(순정 긴급제동·순정 크루즈 감속) 카메라 값을 그대로 보냄 (판다도 이것만 예외 허용).
  돌려주는 값: (메시지, 실제로 보낸 가속(m/s^2), 카메라 값을 그대로 보냈는지)"""
  jn = 5 / 50
  if not enabled or gas_override:
    a_val, a_raw = 0.0, 0.0
  else:
    a_raw = float(accel)
    a_val = float(np.clip(accel, accel_last - jn, accel_last + jn))

  values = {k: v for k, v in cam.items() if k != "CHECKSUM"}
  values["COUNTER"] = counter % 256
  cam_val, cam_raw = float(cam.get("aReqValue", 0.0)), float(cam.get("aReqRaw", 0.0))
  cam_min = min(cam_val, cam_raw)
  if not enabled:
    cam_brakes = cam_val < -0.05 or cam_raw < -0.05
  elif passing:
    cam_brakes = cam_min < CAM_PASS_RELEASE
  else:
    cam_brakes = cam_min < CAM_PASS_BRAKE
  # 카메라가 정차 유지 중(순정은 RES를 눌러야 출발)이면 약한 정차 유지 제동은 따르지 않음 (오파가 출발할 수 있게).
  # 세게 서려는 건(긴급제동 등) 정차 중이어도 그대로 통과
  if cam.get("CRUISE_STANDSTILL", 0) == 1 and min(cam_val, cam_raw) > CAM_STRONG_BRAKE:
    cam_brakes = False
  # 오파 롱컨이 꺼져 있을 땐 센 제동(긴급제동급)만 통과: 약한 순정 크루즈 감속까지 보내면 차가 크루즈 켜진 걸로 앎
  if cam_brakes and not enabled and min(cam_val, cam_raw) > CAM_STRONG_BRAKE:
    cam_brakes = False
  margin = 0.0 if passing else CAM_PASS_MARGIN
  if cam_brakes and (not enabled or cam_min < min(a_val, a_raw) - margin):
    return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values), min(cam_val, cam_raw), True

  values.update({
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": 1,
    "StopReq": 1 if (enabled and stopping) else 0,
    # 카메라(순정)는 정차 뒤 RES를 받기 전까지 '정차 유지' 상태로 남아서, 그 값을 그대로 복사하면 오파가 출발해 달리는 중에도
    # 계기판에 '전방 차량 출발 시 스위치 또는 페달을 조작하십시오'가 계속 뜸. 오파가 정차 중일 때만 카메라 값을 따른다
    "CRUISE_STANDSTILL": int(cam.get("CRUISE_STANDSTILL", 0)) if (enabled and stopping) else 0,
    "aReqValue": a_val,
    "aReqRaw": a_raw,
    "VSetDis": set_speed,
    "JerkLowerLimit": 5 if enabled else 1,
    "JerkUpperLimit": 3.0,
    "DISTANCE_SETTING": hud_control.leadDistanceBars,
  })
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values), a_val, False


def create_spas_messages(packer, CAN, left_blink, right_blink):
  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("SPAS1", CAN.ECAN, values))

  blink = 0
  if left_blink:
    blink = 3
  elif right_blink:
    blink = 4
  values = {
    "BLINKER_CONTROL": blink,
  }
  ret.append(packer.make_can_msg("SPAS2", CAN.ECAN, values))

  return ret


def create_fca_warning_light(packer, CAN, frame):
  ret = []

  if frame % 2 == 0:
    values = {
      'AEB_SETTING': 0x1,  # show AEB disabled icon
      'SET_ME_2': 0x2,
      'SET_ME_FF': 0xff,
      'SET_ME_FC': 0xfc,
      'SET_ME_9': 0x9,
    }
    ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))
  return ret


def create_adrv_messages(packer, CAN, frame):
  # messages needed to car happy after disabling
  # the ADAS Driving ECU to do longitudinal control

  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("ADRV_0x51", CAN.ACAN, values))

  ret.extend(create_fca_warning_light(packer, CAN, frame))

  if frame % 5 == 0:
    values = {
      'SET_ME_1C': 0x1c,
      'SET_ME_FF': 0xff,
      'SET_ME_TMP_F': 0xf,
      'SET_ME_TMP_F_2': 0xf,
    }
    ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

    values = {
      'SET_ME_E1': 0xe1,
      'SET_ME_3A': 0x3a,
    }
    ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

  if frame % 20 == 0:
    values = {
      'SET_ME_15': 0x15,
    }
    ret.append(packer.make_can_msg("ADRV_0x345", CAN.ECAN, values))

  if frame % 100 == 0:
    values = {
      'SET_ME_22': 0x22,
      'SET_ME_41': 0x41,
    }
    ret.append(packer.make_can_msg("ADRV_0x1da", CAN.ECAN, values))

  return ret


def hkg_can_fd_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0
  for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 0) & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  if len(d) == 8:
    crc ^= 0x5F29
  elif len(d) == 16:
    crc ^= 0x041D
  elif len(d) == 24:
    crc ^= 0x819D
  elif len(d) == 32:
    crc ^= 0x9F5B
  return crc
