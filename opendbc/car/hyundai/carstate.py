from collections import deque
import copy
import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, DT_CTRL, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.junpilot_navi import Pv5Navi, message_fresh, valid_limit
from opendbc.car.hyundai.junpilot_cutin import CutInDetector, RADAR_ADDRS, RADAR_MSG
from opendbc.car.hyundai.junpilot_sidefront import SideFront
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams
from opendbc.car.interfaces import CarStateBase

ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
STANDSTILL_THRESHOLD = 12 * 0.03125

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}


PV5_HDA_MSG = "CANFD_HDA_INFO_364"
PV5_STATUS_MSG = "CANFD_NAVI_STATUS_380"
PV5_NO_COUNTER = ("ACCELERATOR", "MANUAL_SPEED_LIMIT_ASSIST", "CRUISE_BUTTONS_ALT2")  # 카운터가 2씩 증가


JP_CUTIN_EVERY = 5  # 100Hz 중 5번에 1번 = 20Hz (레이더 주기)

class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.lda_button = 0
    self.pv5_btn_msg = None  # 준파일럿: PV5 0x10B 마지막 값 (버튼 대신 누르기용)
    self.jp_cam_hold = False  # 준파일럿: PV5 순정 크루즈 정차 유지 중
    self.jp_cam_standstill = False  # 준파일럿: PV5 카메라 SCC_CONTROL CRUISE_STANDSTILL 비트 (판다가 롱컨 RES 허용에 쓰는 것과 같음)
    self.pv5_aci_fault, self.pv5_aci_active = 0, True  # 준파일럿: 각도 조향 고장·작동 상태
    self.lfa_alt = None  # 준파일럿: 카메라의 각도 조향 요청(LFA_ALT 0xCB) 마지막 값
    self.mdps_frames: list[dict] = []
    self.ccnc_frames: list[dict] = []  # 준파일럿: 계기판 표시(0x161) 프레임들
    self.lfahda_frames: list[dict] = []  # 준파일럿: 카메라가 보낸 LFA/HDA 아이콘(0x1E0) 프레임들

    self.gear_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0
    self.jp_navi = Pv5Navi() if CP.carFingerprint == CAR.KIA_PV5 else None
    self.jp_cutin = CutInDetector()
    self.jp_cutin_frame = -1
    self.jp_cutin_out = (0.0, 0.0, 0.0)
    self.jp_side = SideFront()
    self.jp_side_out = (False, False)

    self.cruise_info = {}

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)

  def recent_button_interaction(self) -> bool:
    # On some newer model years, the CANCEL button acts as a pause/resume button based on the PCM state
    # To avoid re-engaging when openpilot cancels, check user engagement intention via buttons
    # Main button also can trigger an engagement on these cars
    return any(btn in ENABLE_BUTTONS for btn in self.cruise_buttons) or any(self.main_buttons)

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self.CP.flags & HyundaiFlags.CANFD:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    cp_cruise = cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    self.parse_wheel_speeds(ret,
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.standstill = cp.vl["WHL_SPD11"]["WHL_SPD_FL"] <= STANDSTILL_THRESHOLD and cp.vl["WHL_SPD11"]["WHL_SPD_RR"] <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    ret.vEgoCluster = self.cluster_speed * speed_conv

    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    # cruise state
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    else:
      ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv

    ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
    ret.brakeHoldActive = cp.vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
    ret.parkingBrake = cp.vl["TCS13"]["PBRAKE_ACT"] == 1
    ret.espDisabled = cp.vl["TCS11"]["TCS_PAS"] == 1
    ret.espActive = cp.vl["TCS11"]["ABS_ACT"] == 1
    ret.accFaulted = cp.vl["TCS13"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gasPressed = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] > 0
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gasPressed = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] > 0
      else:
        ret.gasPressed = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] > 0
    else:
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC:
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.flags & HyundaiFlags.HAS_BSM:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0

    # save the entire LKAS11 and CLU11
    self.lkas11 = copy.copy(cp_cam.vl["LKAS11"])
    self.clu11 = copy.copy(cp.vl["CLU11"])
    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
    self.main_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"])
    if self.CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
      self.lda_button = cp.vl["BCM_PO_11"]["LDA_BTN"]

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    ret.blockPcmEnable = not self.recent_button_interaction()

    # low speed steer alert hysteresis logic (only for cars with steer cut off above 10 m/s)
    if ret.vEgo < (self.CP.minSteerSpeed + 2.) and self.CP.minSteerSpeed > 10.:
      self.low_speed_alert = True
    if ret.vEgo > (self.CP.minSteerSpeed + 4.):
      self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    return ret

  def update_canfd(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.CP.flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID):
      ret.gasPressed = cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] > 1e-5
    else:
      ret.gasPressed = bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"])

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1

    # 준파일럿: PV5는 DOORS_SEATBELTS(0x411)·BLINKERS(0x413)를 보내지 않음 (실차 로그 확인)
    pv5 = self.CP.carFingerprint == CAR.KIA_PV5
    if not pv5:
      ret.doorOpen = cp.vl["DOORS_SEATBELTS"]["DRIVER_DOOR"] == 1
      ret.seatbeltUnlatched = cp.vl["DOORS_SEATBELTS"]["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    # TODO: figure out positions
    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"],
    )
    ret.standstill = cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"] <= STANDSTILL_THRESHOLD and \
                     cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"] <= STANDSTILL_THRESHOLD

    ret.steeringRateDeg = cp.vl["STEERING_SENSORS"]["STEERING_RATE"]
    ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"]
    ret.steeringTorque = cp.vl["MDPS"]["MDPS_StrTqSnsrVal"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["MDPS_OutTqVal"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS"]["MDPS_LkaFailSta"] != 0
    if pv5:
      # 준파일럿: PV5는 각도 조향이라 고장도 각도 조향(LV2) 쪽 신호로 알린다 (예전엔 안 봤음, 2027-01-03).
      # 비트 1 = 조향 모터 고장, 비트 4 = 일시 사용 불가. 2(조향 모터 밖의 문제)는 카메라가 쉴 때 평소에도 떠서 뺌
      self.pv5_aci_fault = int(cp.vl["MDPS"]["MDPS_ADAS_AciFltSig_Lv2"])
      self.pv5_aci_active = int(cp.vl["MDPS"]["MDPS_ADASAciActvSta_Lv2"]) == 2
      ret.steerFaultTemporary = ret.steerFaultTemporary or bool(self.pv5_aci_fault & 5)

    # TODO: alt signal usage may be described by cp.vl['BLINKERS']['USE_ALT_LAMP']
    left_blinker_sig, right_blinker_sig = "LEFT_LAMP", "RIGHT_LAMP"
    if self.CP.carFingerprint == CAR.HYUNDAI_KONA_EV_2ND_GEN:
      left_blinker_sig, right_blinker_sig = "LEFT_LAMP_ALT", "RIGHT_LAMP_ALT"
    if pv5:
      bl = cp.vl["BLINKERS_ALT"]
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, bl["LEFT_LAMP"] or bl["LEFT_LAMP_ALT"],
                                                                        bl["RIGHT_LAMP"] or bl["RIGHT_LAMP_ALT"])
    else:
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["BLINKERS"][left_blinker_sig],
                                                                        cp.vl["BLINKERS"][right_blinker_sig])
    if self.CP.flags & HyundaiFlags.HAS_BSM:
      ret.leftBlindspot = bool(cp.vl["ADAS_CMD_50_50ms"]["BCW_LtIndSta"])
      ret.rightBlindspot = bool(cp.vl["ADAS_CMD_50_50ms"]["BCW_RtIndSta"])

    # cruise state
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    ret.cruiseState.available = cp.vl["TCS"]["ACCEnable"] == 0
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.enabled = cp.vl["TCS"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      if self.CP.carFingerprint == CAR.KIA_PV5:
        # PV5: ACC_REQ는 우리가 보낸 SCC_CONTROL을 차가 실행 중이라는 뜻이라 '순정 크루즈 켜짐'으로 보지 않음
        # (그대로 두면 6초 뒤 cruiseMismatch). 오파가 꺼져 있을 땐 ACCMode 0만 보냄 (센 카메라 제동 통과만 예외)
        ret.cruiseState.enabled = False
        # 준파일럿 롱컨: 카메라가 계산한 SCC_CONTROL(차로는 판다가 막음)을 기억해 두고,
        # 카메라가 더 세게 서려고 하면(긴급제동 포함) 그 값을 그대로 보냄 (carcontroller)
        self.cruise_info = copy.copy(cp_cam.vl["SCC_CONTROL"])
        # 카메라(순정)가 버튼으로 바꾼 차간거리 단계 = 계기판에 보이는 단계. 오파 롱컨도 이걸 따라감
        cam_gap = int(cp_cam.vl["SCC_CONTROL"]["DISTANCE_SETTING"])
        ret.junpilotCruiseGap = cam_gap if 1 <= cam_gap <= 4 else 0
        # 순정(카메라) 설정속도 = 계기판 숫자. 오파 롱컨도 이 숫자로 달림 (켜고 끌 때 숫자가 바뀌지 않게)
        cam_set = cp_cam.vl["SCC_CONTROL"]["VSetDis"]
        main_on = cp_cam.vl["SCC_CONTROL"]["MainMode_ACC"] == 1
        ret.cruiseState.speed = cam_set * speed_factor if (main_on and 0 < cam_set < 255) else 0.0
        # ACCMode 1 작동, 2 가속페달 오버라이드, 3 정차 유지 / 0 꺼짐, 4 일시정지(브레이크·취소)
        ret.junpilotCamCruise = main_on and int(cp_cam.vl["SCC_CONTROL"]["ACCMode"]) in (1, 2, 3)
        # 순정(카메라)이 '정차 유지' 중 = 계기판 '전방 차량 출발 시 스위치 또는 페달을 조작하십시오'.
        # 오파가 출발해도 RES를 받기 전까지 이 상태로 남아 메시지가 안 사라짐 → carcontroller가 RES를 대신 눌러 풀어 줌
        self.jp_cam_hold = main_on and (int(cp_cam.vl["SCC_CONTROL"]["ACCMode"]) == 3 or
                                        int(cp_cam.vl["SCC_CONTROL"]["CRUISE_STANDSTILL"]) == 1)
        self.jp_cam_standstill = int(cp_cam.vl["SCC_CONTROL"]["CRUISE_STANDSTILL"]) == 1
    else:
      cp_cruise_info = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp
      ret.cruiseState.enabled = cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] in (1, 2)
      ret.cruiseState.standstill = cp_cruise_info.vl["SCC_CONTROL"]["CRUISE_STANDSTILL"] == 1
      ret.cruiseState.speed = cp_cruise_info.vl["SCC_CONTROL"]["VSetDis"] * speed_factor
      ret.junpilotCruiseGap = int(min(max(cp_cruise_info.vl["SCC_CONTROL"]["DISTANCE_SETTING"], 1), 4))  # 준파일럿 화면 표시용
      self.cruise_info = copy.copy(cp_cruise_info.vl["SCC_CONTROL"])

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if self.CP.flags & HyundaiFlags.EV:
      ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1

    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    if self.CP.carFingerprint != CAR.KIA_PV5:
      self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
      self.main_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["ADAPTIVE_CRUISE_MAIN_BTN"])
    self.lda_button = cp.vl[self.cruise_btns_msg_canfd]["LDA_BTN"]
    if self.CP.carFingerprint == CAR.KIA_PV5:
      # 준파일럿: PV5 버튼은 CRUISE_BUTTONS_ALT2(0x10B)에 있음 (실차 rlog 확인)
      # 1=RES+, 2=SET-, 3=차간거리, 8=크루즈 켜기/끄기, LFA_BTN=차선중앙
      self.lda_button = cp.vl["CRUISE_BUTTONS_ALT2"]["LFA_BTN"]
      self.pv5_btn_msg = copy.copy(cp.vl["CRUISE_BUTTONS_ALT2"])
      raw = [int(v) for v in cp.vl_all["CRUISE_BUTTONS_ALT2"]["CRUISE_BUTTONS"]]
      if raw:
        self.cruise_buttons.extend([v if v <= 4 else 0 for v in raw])
        self.main_buttons.extend([1 if v == 8 else 0 for v in raw])
    self.buttons_counter = cp.vl[self.cruise_btns_msg_canfd]["COUNTER"]
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.CP.flags & HyundaiFlags.ANGLE_CONTROL:
      self.lfa_alt = copy.copy(cp_cam.vl["LFA_ALT"])
      va = cp.vl_all["MDPS"]
      n = len(va["COUNTER"])
      self.mdps_frames = [{k: vals[i] for k, vals in va.items() if len(vals) == n} for i in range(n)]
      vc = cp_cam.vl_all["CCNC_0x161"]
      n = len(vc["COUNTER"])
      self.ccnc_frames = [{k: vals[i] for k, vals in vc.items() if len(vals) == n} for i in range(n)]
      vh = cp_cam.vl_all["LFAHDA_CLUSTER"]
      n = len(vh["COUNTER"])
      self.lfahda_frames = [{k: vals[i] for k, vals in vh.items() if len(vals) == n} for i in range(n)]
    if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.lfa_block_msg = copy.copy(cp_cam.vl["CAM_0x362"] if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT
                                          else cp_cam.vl["CAM_0x2a4"])

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    ret.blockPcmEnable = not self.recent_button_interaction()

    # 준파일럿: PV5 순정 내비 단속 정보
    if self.jp_navi is not None and Bus.alt in can_parsers:
      cp_alt = can_parsers[Bus.alt]
      now = cp._last_update_nanos
      kind, limit = self.jp_navi.update(cp.vl[PV5_HDA_MSG], message_fresh(cp, PV5_HDA_MSG, now),
                                        cp_alt.vl[PV5_STATUS_MSG], message_fresh(cp_alt, PV5_STATUS_MSG, now),
                                        ret.vEgo, DT_CTRL)
      ret.junpilotNaviKind, ret.junpilotNaviLimit = kind, limit
      # 지금 도로 제한속도 (크루즈 처음 켤 때 설정속도로 씀)
      hda_kph = int(cp.vl[PV5_HDA_MSG].get("SPEED_LIMIT", 0))
      if message_fresh(cp, PV5_HDA_MSG, now) and valid_limit(hda_kph):
        ret.junpilotRoadLimit = hda_kph * CV.KPH_TO_MS

    # 준파일럿: 옆 차선 끼어들기 감지 (레이더 트랙). 레이더가 20Hz라 계산도 20Hz로만 (콤마 부하 줄이기)
    if Bus.radar in can_parsers:
      self.jp_cutin_frame += 1
      if self.jp_cutin_frame % JP_CUTIN_EVERY == 0:
        cpr = can_parsers[Bus.radar]
        tracks = [cpr.vl[RADAR_MSG.format(a)] for a in RADAR_ADDRS]
        # 우리 진행 곡률 (조향각 기준): 커브에서 옆 차 가로 위치를 경로 기준으로 보정
        curv = math.radians(ret.steeringAngleDeg) / max(self.CP.steerRatio, 1.0) / max(self.CP.wheelbase, 1.0)
        v, d = self.jp_cutin.update(tracks, ret.vEgo, DT_CTRL * JP_CUTIN_EVERY, curv,
                                    bool(ret.leftBlinker or ret.rightBlinker))
        self.jp_cutin_out = (v, d, self.jp_cutin.y if v > 0 else 0.0)
        self.jp_side_out = self.jp_side.update(DT_CTRL * JP_CUTIN_EVERY, tracks, ret.vEgo, curv, bool(ret.leftBlinker), bool(ret.rightBlinker),
                                               bool(ret.leftBlindspot), bool(ret.rightBlindspot))
      ret.junpilotCutInSpeed, ret.junpilotCutInDist, ret.junpilotCutInLat = self.jp_cutin_out
      # 차선을 바꾸려는 쪽 앞에 차가 있어도 '옆에 차 있음'으로 (차선 변경 시작을 막고 안내)
      ret.leftBlindspot = bool(ret.leftBlindspot or self.jp_side_out[0])
      ret.rightBlindspot = bool(ret.rightBlindspot or self.jp_side_out[1])

    return ret

  def get_can_parsers_canfd(self, CP):
    msgs = []
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # TODO: this can be removed once we add dynamic support to vl_all
      msgs += [
        # this message is 50Hz but the ECU frequently stops transmitting for ~0.5s
        ("CRUISE_BUTTONS", 1)
      ]
    pv5 = CP.carFingerprint == CAR.KIA_PV5
    if pv5:
      # 준파일럿: 순정 내비 단속 정보. 없어도 CAN 오류가 나지 않도록 생존 검사 제외(nan)
      msgs.append((PV5_HDA_MSG, math.nan))
      msgs.append(("CRUISE_BUTTONS_ALT2", math.nan))
    parsers = {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt],
                         [("LFA_ALT", math.nan), ("CCNC_0x161", math.nan), ("LFAHDA_CLUSTER", math.nan)]
                         if CP.flags & HyundaiFlags.ANGLE_CONTROL else [], CanBus(CP).CAM),
    }
    if pv5:
      parsers[Bus.alt] = CANParser(DBC[CP.carFingerprint][Bus.pt], [(PV5_STATUS_MSG, math.nan)], CanBus(CP).ACAN)
      # 준파일럿: 전방 레이더 트랙 (끼어들기 감지용). 없어도 CAN 오류가 나지 않게 생존 검사 제외
      parsers[Bus.radar] = CANParser("hyundai_canfd_radar_generated", [(RADAR_MSG.format(a), math.nan) for a in RADAR_ADDRS],
                                     CanBus(CP).ACAN)
      # 준파일럿: PV5는 이 두 메시지의 카운터가 규칙대로 늘지 않음 (실차 rlog 확인, 당근파일럿도 카운터 검사 제외)
      pt = parsers[Bus.pt]
      for name in PV5_NO_COUNTER:
        addr = pt.dbc.name_to_msg[name].address
        if addr not in pt.addresses:
          pt._add_message(name)
        pt.message_states[addr].ignore_counter = True
    return parsers

  def get_can_parsers(self, CP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
