import numpy as np
from dataclasses import replace
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.lateral import apply_driver_steer_torque_limits, apply_steer_angle_limits_vm, common_fault_avoidance
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.junpilot_buttons import JunpilotButtonFollower, JunpilotGapSetter, GAP_BUTTON, BURST as JP_BURST

JP_PRESS_FRAMES = 3    # 한 번 누를 때 버튼 프레임 수 (원래 프레임 간격 40ms → 약 0.12초)
JP_RELEASE_FRAMES = 1  # 누름 사이 떼는 프레임 수
from opendbc.car.hyundai import hyundaicanfd, hyundaican
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, Buttons, CarControllerParams, CAR
from opendbc.car.interfaces import CarControllerBase

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# EPS faults if you apply torque while the steering angle is above 90 degrees for more than 1 second
# All slightly below EPS thresholds to avoid fault
MAX_ANGLE = 85
MAX_ANGLE_FRAMES = 89
MAX_ANGLE_CONSECUTIVE_FRAMES = 2

# On some HKG CAN and CAN FD non-CANFD_ALT_BUTTONS, the cancel button (CF_Clu_CruiseSwState / CRUISE_BUTTONS = 4) is
# a pause/resume toggle, not a dedicated cancel. Firing it mid-brake inadvertently can cause a re-enable attempt
# and triggers the "SCC Conditions Not Met" alert. Delaying the button send lets factory SCC disengage
# naturally on brake press. We send ~100 ms later if it fails to do so, or if we want to cancel for another reason.
CANCEL_BUTTON_DELAY_FRAMES = 10


def process_hud_alert(enabled, fingerprint, hud_control):
  sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))

  # initialize to no line visible
  # TODO: this is not accurate for all cars
  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:  # HUD alert only display when LKAS status is active
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  # initialize to no warnings
  left_lane_warning = 0
  right_lane_warning = 0
  if hud_control.leftLaneDepart:
    left_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2
  if hud_control.rightLaneDepart:
    right_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning


# 준파일럿 각도 조향
ANGLE_FILTER_TAU = 0.05  # 20Hz 계단을 이어주는 정도 (고속)
# 저속 부드럽게: 속도(km/h)별 목표 각도 필터 시간상수(초)·무시할 작은 변화(도)·조향 힘
FILTER_SPEED_KPH = [0., 10., 20., 40., 60.]
ANGLE_FILTER_TAUS = [0.15, 0.13, 0.10, 0.06, ANGLE_FILTER_TAU]
LOW_SPEED_KPH = [0., 10., 20., 30.]
ANGLE_DEADBAND = [0.4, 0.3, 0.15, 0.0]
GAIN_SPEED_KPH = [0., 10., 30., 60.]
GAIN_BY_SPEED = [150., 170., 215., 234.]
DRIVER_TQ_TAU = 0.12
ANGLE_OVERRIDE_TORQUE = 250.
# 저속 회전 양보
TURN_YIELD_SPEED = 30. / 3.6   # m/s, 기본값 (설정에서 0~40km/h로 바꿈)
TURN_YIELD_RELEASE_TIME = 1.5  # s, 양보가 끝난 뒤 이 시간에 걸쳐 천천히 다시 잡음 (회전 끝 깜빡이가 꺼질 때 확 꺾이던 문제)
TURN_YIELD_RELEASE_TAU = 0.8   # s, 그동안 목표 각도를 이만큼 천천히 따라감
TURN_YIELD_RELEASE_GAIN_UP = 0.6
TURN_YIELD_RELEASE_RATE = 30.  # deg/s, 그동안 핸들 각도를 이보다 빨리 바꾸지 않음
TURN_YIELD_TORQUE = 55.        # 깜빡이를 켠 상태에서 이만큼만 돌려도 양보 (평소 250). 80→55: 더 살짝 돌려도 넘겨줌
TURN_YIELD_GAIN = 8.           # 양보 중 조향 힘 (평소 234, 운전자 개입 85). 20→8: 넘겨준 뒤 잡는 느낌 줄임
TURN_YIELD_GAIN_DOWN = 15.      # 프레임당, 약 0.15초 만에 내려감
# 운전자 개입 따라가기 (속도 무관): 커브에서 운전자가 확실히 더/덜 돌리면 모델 각도로 버티지 않고 운전자 각도를 따라감
# (63·64번 주행: 커브마다 운전자 토크 300~700이 수 초씩 이어짐 = 오파가 계속 버팀, 손을 놓으면 1초 만에 모델 각도로 확 당김)
DRIVER_FOLLOW_TORQUE = 300.    # 걸러진 운전자 토크가 이보다 크고
DRIVER_FOLLOW_TIME = 0.2       # s, 이만큼 이어지면 따라가기 시작
DRIVER_FOLLOW_END_TORQUE = 150.
DRIVER_FOLLOW_END_TIME = 0.3   # s, 이 토크 아래로 이만큼 있으면 끝 (그다음은 회전 양보처럼 천천히 다시 잡음)
DRIVER_FOLLOW_HINT = 1.5       # deg, 따라가는 동안에도 모델 쪽으로 이만큼만 살짝 당김 (방향 알려 주기)
DRIVER_RELEASE_TIME = 1.2      # s
# 빠른 양보 (12/27 사용자: "핸들에 힘을 줘야 하는 순간에 자꾸 힘겨루기를 한다"). 설정으로 켬
# 12/27 기록: 30km/h 위에서 힘을 준 160번 중 핸들이 따라온 각은 중앙값 3~7도, 넘기기까지 0.3초 넘게 걸리고 넘긴 뒤에도 힘 85로 버팀.
# 핸들이 '운전자가 미는 쪽으로 명령보다 앞서 나가면' 의도로 보고 바로 넘긴다. 손만 얹은 것(토크는 있지만 핸들은 명령대로)은 제외.
# 커브 바깥쪽 토크는 손 무게·반발력일 수 있어 기준을 높인다 (힘을 빼면 핸들이 풀리므로).
QUICK_TAU = 0.04               # s
QUICK_TORQUE, QUICK_LEAD = 180., 0.7          # 토크와 앞선 각도(도)
QUICK_OUT_TORQUE, QUICK_OUT_LEAD = 270., 1.5  # 커브 바깥쪽
QUICK_CURVE_ANGLE = 4.         # deg, 이보다 꺾여 있으면 커브로 봄
QUICK_DEEP_ANGLE = 45.         # deg, 이보다 꺾인 급커브의 바깥쪽 토크는 원래 기준만 씀 (12/22 램프 핸들 풀림)
QUICK_TIME = 0.05              # s
QUICK_GAIN_ANGLE = [10., 40.]  # 넘긴 동안 조향 힘: 직선·완만한 길은 거의 놓고, 많이 꺾인 커브는 85까지만
QUICK_GAIN = [30., 85.]
QUICK_GAIN_DOWN = 12.          # 프레임당 (234→30 약 0.17초)
QUICK_END_TORQUE, QUICK_END_TIME = 80., 0.5   # 놓은 것으로 봄 (짧으면 줬다 뺏기를 되풀이함: 0.12초 82번 → 0.5초 18번)
QUICK_FREE_TORQUE, QUICK_FREE_TIME = 35., 0.25  # 손을 완전히 뗀 것
QUICK_BACK_ERR = 2.5           # deg, 오파가 가려는 각도와 이만큼 안이면 '제 궤도' → 바로 다시 잡음
QUICK_BACK_TORQUE = 100.       # 제 궤도면 이만큼 힘이 남아 있어도
QUICK_BACK_TIME, QUICK_AWAY_TIME = 0.25, 0.8   # s, 다시 잡는 시간 (제 궤도 / 벗어나 있을 때는 천천히)
QUICK_BACK_GAIN_UP, QUICK_AWAY_GAIN_UP = 6., 2.5
# 저속에서 넘겨줬다 도로 뺏기를 되풀이하던 것: 돌리는 도중 힘이 잠깐 약해져도 '놓음'으로 봤음 (순간 토크 40 아래면 바로 끝)
QUICK_LOW_SPEED = 40. / 3.6    # m/s
QUICK_LOW_END_TIME = 1.0       # s, 저속에서 핸들이 꺾여 있거나 깜빡이 중이면 이만큼 이어져야 놓은 것
QUICK_LOW_ANGLE = 8.           # deg
QUICK_STILL_RATE = 15.         # deg/s, 핸들이 이보다 빨리 움직이는 중이면 '제 궤도'로 보지 않음
# 같이 돌려주기: 넘긴 동안 명령각을 운전자가 미는 쪽으로 조금 앞세워 힘을 보탬. 운전자 토크가 있어야만, 토크에 비례해서만.
HELP_TORQUE = [120., 300.]
HELP_LEAD = 1.5                # deg, 최대 앞세우는 각도
HELP_SPEED_KPH = [45., 65.]    # 이 사이에서 줄어 고속에서는 보태지 않음 (넘겨주기만)
HELP_YIELD_GAIN = 45.          # 저속 회전 양보 중 보탤 때의 조향 힘 (원래 8)
# 급커브 양보: 핸들을 크게 꺾는 커브(목표나 실제 각도가 90도 넘게)에서는 깜빡이 없이도 살짝 돌리면 바로 넘겨줌.
# PV5 조향 신호는 120도까지라 헤어핀은 오파 혼자 못 돌고, 사람이 거들면 오파가 버텨서 무거웠음 (12/11 사용자 보고)
SHARP_YIELD_ANGLE = 90.        # deg
SHARP_YIELD_SPEED = 50. / 3.6  # m/s, 이보다 느릴 때만
# 12/22 10:27 램프(핸들 80~111도, 28~31km/h): 손을 얹거나 커브 반발력만으로도 걸러진 토크가 커브 내내 55를 넘어서(86%)
# 목표가 90도를 넘자마자 넘기기로 들어가 힘이 213→8로 빠지고, 핸들이 0.3초 만에 84→47도로 풀림 (5번 반복).
# → 깜빡이가 없으면 '운전자가 커브 안쪽으로 오파 명령보다 더 돌리고 있을 때'만 넘기고, 넘긴 뒤에도 힘을 85까지만 뺀다.
#   명령각은 핸들을 그대로 따라가므로 무겁지 않고, 손을 놓아도 핸들이 제자리로 튀지 않는다.
#   커브 바깥쪽으로 세게 돌리는 건 운전자 따라가기(300 넘게 0.2초)가 처리한다.
SHARP_YIELD_TORQUE = 80.        # 커브 안쪽 방향만 (반발력은 항상 바깥쪽이라 안 걸림)
SHARP_YIELD_LEAD = 1.0         # deg, 핸들이 명령각보다 커브 안쪽으로 이만큼 앞서 있으면 운전자가 돌리는 것
SHARP_YIELD_GAIN = 85.         # 순정 카메라가 운전자 개입 때 쓰는 값
# 핸들 풀림 막지 않기: 실제 핸들이 오파 명령보다 모델 목표 쪽으로 더 가 있으면(저절로·사람이 푸는 중) 붙잡지 않음.
# 급커브를 나와 힘을 빼면 오파가 크게 꺾인 각도를 붙잡고 초당 30도로 천천히 풀어 위험했음 (12/11 사용자 보고)
UNWIND_GAP = 3.                # deg, 이보다 더 앞서 있으면
UNWIND_SPEED = 60. / 3.6       # m/s, 이보다 느릴 때만
UNWIND_GAIN = 10.              # 그동안 조향 힘 (평소 150~234, 회전 양보 8): 명령이 따라올 때까지 거의 놓아 둠
UNWIND_GAIN_DOWN = 15.         # 프레임당
# 목표가 아직 크게 꺾여 있으면(커브 한가운데) 힘을 다 빼지 않음: 다 빼면 핸들이 튀어 풀림 (12/22 램프)
UNWIND_KEEP_ANGLE = [15., 45.]
UNWIND_KEEP_GAIN = [UNWIND_GAIN, 85.]
# 같이 돌리기 (12/13 사용자 요청·로그): 오파가 돌리려는 쪽으로 운전자가 거들면 힘을 빼지 않고 함께 돌림.
# 예전엔 거들기만 해도 '운전자가 잡았다'로 보고 힘을 85(급커브는 8)까지 빼서 핸들을 통째로 넘겼음.
# 운전자가 오파보다 더 돌리거나 반대로 돌릴 때만 지금처럼 넘겨줌.
ASSIST_ERR = 2.0               # deg, 목표가 실제 핸들보다 이만큼 더 앞서 있고 운전자 토크가 그쪽이면 '거드는 중'
ASSIST_HOLD = 0.2              # s, 잠깐 조건이 끊겨도 이만큼은 거드는 중으로 봄 (깜빡임 방지)
# 12/15 20:41 교차로 좌회전(41→28km/h, 0→160도): 목표는 운전자와 같은 쪽으로 앞서 있었지만, 실제로 보내는 명령각이
# 돌리는 속도 제한 때문에 핸들보다 뒤처졌음(41.6초 핸들 4.3도·명령 3.0도). 그 상태로 힘을 유지해 핸들을 뒤로 붙잡았음.
# → 명령각이 핸들보다 ASSIST_LAG 넘게 뒤처지면 거들기가 아님(운전자가 오파보다 빨리 돌리는 중) → 운전자 따라가기로 넘김.
# (예전 수정은 운전자 토크 350 넘으면 끝냈는데, 12/13 '세게 거들어도 힘 유지'까지 깨서 바꿈)
ASSIST_LAG = 1.0               # deg
ASSIST_MAX_TORQUE = 1000.      # 이보다 세게 돌리면 무조건 거들기가 아님 (마지막 안전장치)
# 저속 핸들 돌리는 속도 상한 (deg/프레임, 100Hz). 예전엔 모든 속도에서 0.5(초당 50도)라 급커브에서
# 목표를 못 따라감 (09:03:13: 목표 -126도, 실제 -83도). 판다는 차량 모델 기준 횡가속도 변화 한계로 따로 막음
# (20km/h에서 초당 약 470도까지 허용) → 판다 코드는 그대로.
ANGLE_RATE_KPH = [0., 15., 30., 50.]
ANGLE_RATE_BY_SPEED = [1.2, 1.2, 0.9, 0.5]

class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.CAN = CanBus(CP)
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.angle_limit_counter = 0

    self.accel_last = 0
    self.apply_torque_last = 0
    self.car_fingerprint = CP.carFingerprint
    self.last_button_frame = 0
    self.jp_buttons = JunpilotButtonFollower(is_metric=True)  # 준파일럿: 한국 km/h 기준
    self.jp_gap = JunpilotGapSetter()
    self.jp_pv5 = CP.carFingerprint == CAR.KIA_PV5
    self.jp_resume_frame = -100
    self.jp_hold_tries = 0
    self.jp_acc_counter = 0
    self.jp_cam_brake = False  # 롱컨: 카메라 제동을 그대로 보내는 중
    # 준파일럿 (PV5) 버튼 누르기: 원래 0x10B는 40ms마다 짝수 카운터로 옴. 그 사이에 홀수 카운터(원래+1)로
    # 버튼 프레임을 끼워 넣어 카운터가 겹치지 않게 함 (예전엔 한꺼번에 5개를 보내 원래 프레임과 겹쳐 절반쯤 무시됨)
    self.jp_btn_queue: list[int] = []
    self.jp_btn_cur = Buttons.NONE
    self.jp_btn_hold = 0      # 이 버튼을 더 보낼 원래 프레임 수
    self.jp_btn_release = 0   # 다음 누름 전 쉬는 원래 프레임 수
    self.jp_btn_last_cnt = -1
    self.cancel_counter = 0
    # 준파일럿: 각도 조향 차 (PV5)
    self.angle_control = bool(CP.flags & HyundaiFlags.ANGLE_CONTROL)
    self.apply_angle_last = 0.0
    self.angle_gain = 0.0
    self.angle_target_f = 0.0
    self.driver_tq_f = 0.0
    self.turn_yield = False
    self.quick_tq, self.quick_t, self.quick_follow, self.quick_gain_up = 0.0, 0.0, False, 0.0  # 빠른 양보
    self.quick_free_t, self.quick_rate, self.quick_wheel, self.yield_off_t = 0.0, 0.0, 0.0, 0.0
    self.turn_release = 0.0  # 양보 끝난 뒤 남은 천천히 잡기 시간
    self.drv_follow = False
    self.drv_follow_t = 0.0   # 시작/끝 판단용 누적 시간
    self.angle_hold = 0.0
    self.sharp_yield = False
    self.unwind = False
    self.assist_t = 0.0  # 같이 돌리기: 남은 유지 시간
    self.lfa_alt_counter = 0
    self.VM = VehicleModel(CP) if self.angle_control else None

  def _pv5_press(self, CS):
    """원래 0x10B 프레임이 새로 올 때마다 한 번씩: 누르는 중이면 카운터+1로 버튼 프레임을 하나 보냄."""
    cnt = int(CS.pv5_btn_msg.get("COUNTER", 0))
    if cnt == self.jp_btn_last_cnt:
      return []
    self.jp_btn_last_cnt = cnt
    if self.jp_btn_hold == 0 and self.jp_btn_release > 0:
      self.jp_btn_release -= 1
      return []
    if self.jp_btn_hold == 0:
      if not self.jp_btn_queue:
        return []
      self.jp_btn_cur = self.jp_btn_queue.pop(0)
      self.jp_btn_hold = JP_PRESS_FRAMES
    self.jp_btn_hold -= 1
    if self.jp_btn_hold == 0:
      self.jp_btn_release = JP_RELEASE_FRAMES
    self.last_button_frame = self.frame
    return [hyundaicanfd.create_pv5_buttons(self.packer, self.CAN, CS.pv5_btn_msg, cnt + 1, self.jp_btn_cur)]

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl

    # steering torque
    new_torque = int(round(actuators.torque * self.params.STEER_MAX))
    apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)

    # >90 degree steering fault prevention
    self.angle_limit_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringAngleDeg) >= MAX_ANGLE, CC.latActive,
                                                                       self.angle_limit_counter, MAX_ANGLE_FRAMES,
                                                                       MAX_ANGLE_CONSECUTIVE_FRAMES)

    if not CC.latActive:
      apply_torque = 0

    # 준파일럿: 각도 조향 차는 토크 명령을 쓰지 않고 각도 명령(LFA_ALT)으로 조향
    if self.angle_control:
      apply_torque = 0
      apply_steer_req = False
      if CC.latActive:
        self.driver_tq_f += DT_CTRL / (DRIVER_TQ_TAU + DT_CTRL) * (CS.out.steeringTorque - self.driver_tq_f)
      else:
        self.driver_tq_f = 0.0
      tq = abs(self.driver_tq_f)

      # 같이 돌리기: 목표가 실제 핸들보다 앞서 있고 운전자도 그쪽으로 돌리는 중이면 양보하지 않고 힘도 유지
      err = actuators.steeringAngleDeg - CS.out.steeringAngleDeg
      lag = (CS.out.steeringAngleDeg - self.apply_angle_last) * (1.0 if self.driver_tq_f > 0 else -1.0)
      if (CC.latActive and abs(err) > ASSIST_ERR and err * self.driver_tq_f > 0 and lag < ASSIST_LAG and
          tq < ASSIST_MAX_TORQUE):
        self.assist_t = ASSIST_HOLD
      else:
        self.assist_t = max(self.assist_t - DT_CTRL, 0.0) if CC.latActive else 0.0
      assisting = self.assist_t > 0.0

      # 저속 회전 양보: 30km/h 아래에서 깜빡이를 켜고 핸들을 돌리면 운전자에게 핸들을 거의 다 넘김
      # (골목·주차장 진입처럼 크게 꺾을 때 오파가 버텨서 핸들이 무거운 문제). 깜빡이를 끄거나 손을 놓으면 서서히 돌려받음
      yield_speed = float(getattr(CC.cruiseControl, "junpilotTurnYieldSpeed", TURN_YIELD_SPEED))
      low_turn = CC.latActive and CS.out.vEgoRaw < yield_speed and (CS.out.leftBlinker or CS.out.rightBlinker)
      sharp = (CC.latActive and CS.out.vEgoRaw < SHARP_YIELD_SPEED and
               max(abs(actuators.steeringAngleDeg), abs(CS.out.steeringAngleDeg)) > SHARP_YIELD_ANGLE)
      was_yield = self.turn_yield
      quick_on = bool(getattr(CC.cruiseControl, "junpilotQuickYield", False))
      wheel = CS.out.steeringAngleDeg
      into = 1.0 if wheel > 0 else -1.0  # 커브 안쪽 방향
      sharp_drv = sharp and self.driver_tq_f * into > SHARP_YIELD_TORQUE and (wheel - self.apply_angle_last) * into > SHARP_YIELD_LEAD
      if ((low_turn and tq > TURN_YIELD_TORQUE) or sharp_drv) and not assisting:
        if not self.turn_yield:
          self.sharp_yield = sharp and not low_turn
        self.turn_yield = True
      elif self.turn_yield:
        # 핸들을 풀면서 깜빡이가 자동으로 꺼져도, 운전자가 아직 핸들을 잡고 있으면 양보를 유지
        end_speed = (SHARP_YIELD_SPEED if self.sharp_yield else yield_speed) + 10. / 3.6
        self.yield_off_t = self.yield_off_t + DT_CTRL if tq < 40. else 0.0
        hold = QUICK_LOW_END_TIME if quick_on else 0.0
        if not CC.latActive or (tq < 40. and self.yield_off_t >= hold) or CS.out.vEgoRaw > end_speed:
          self.turn_yield = False
      if was_yield and not self.turn_yield:
        self.turn_release = TURN_YIELD_RELEASE_TIME
      elif self.turn_release > 0:
        self.turn_release = max(self.turn_release - DT_CTRL, 0.0) if CC.latActive else 0.0

      # 빠른 양보: 의도가 보이면 바로 따라가기로, 놓거나 제 궤도로 돌아오면 바로 끝냄
      quick = bool(getattr(CC.cruiseControl, "junpilotQuickYield", False)) and CC.latActive
      self.quick_tq += DT_CTRL / (QUICK_TAU + DT_CTRL) * (CS.out.steeringTorque - self.quick_tq) if quick else -self.quick_tq
      qtq = abs(self.quick_tq)
      self.quick_rate += DT_CTRL / (0.1 + DT_CTRL) * ((wheel - self.quick_wheel) / DT_CTRL - self.quick_rate)
      self.quick_wheel = wheel
      help_deg = 0.0
      if quick:
        help_deg = HELP_LEAD * float(np.interp(qtq, HELP_TORQUE, [0., 1.]) * np.interp(CS.out.vEgoRaw * 3.6, HELP_SPEED_KPH, [1., 0.]))
        help_deg *= 1.0 if self.quick_tq > 0 else -1.0
      if quick and not self.turn_yield and not self.drv_follow and not assisting:
        s = 1.0 if self.quick_tq > 0 else -1.0
        lead = (wheel - self.apply_angle_last) * s
        bend = max(abs(wheel), abs(actuators.steeringAngleDeg))
        outward = bend > QUICK_CURVE_ANGLE and s * wheel < 0
        need_tq, need_lead = (QUICK_OUT_TORQUE, QUICK_OUT_LEAD) if outward else (QUICK_TORQUE, QUICK_LEAD)
        intent = qtq > need_tq and lead > need_lead and not (outward and bend > QUICK_DEEP_ANGLE)
        self.quick_t = self.quick_t + DT_CTRL if intent else 0.0
        if self.quick_t >= QUICK_TIME:
          self.drv_follow, self.drv_follow_t, self.quick_t, self.quick_follow = True, 0.0, 0.0, True
      elif quick and self.drv_follow:
        self.quick_follow = True
        near = abs(actuators.steeringAngleDeg - wheel) < QUICK_BACK_ERR and abs(self.quick_rate) < QUICK_STILL_RATE
        done = qtq < QUICK_END_TORQUE or (near and qtq < QUICK_BACK_TORQUE)
        self.quick_t = self.quick_t + DT_CTRL if done else 0.0
        turning = CS.out.vEgoRaw < QUICK_LOW_SPEED and (abs(wheel) > QUICK_LOW_ANGLE or CS.out.leftBlinker or CS.out.rightBlinker)
        self.quick_free_t = self.quick_free_t + DT_CTRL if qtq < QUICK_FREE_TORQUE and not turning else 0.0
        if self.quick_t >= (QUICK_LOW_END_TIME if turning else QUICK_END_TIME) or self.quick_free_t >= QUICK_FREE_TIME:
          self.drv_follow, self.drv_follow_t, self.quick_t, self.quick_free_t = False, 0.0, 0.0, 0.0
          self.turn_release = max(self.turn_release, QUICK_BACK_TIME if near else QUICK_AWAY_TIME)
          self.quick_gain_up = QUICK_BACK_GAIN_UP if near else QUICK_AWAY_GAIN_UP
          self.quick_follow = False
      else:
        self.quick_t = 0.0
      if not self.drv_follow:
        self.quick_follow = False

      # 운전자 개입 따라가기 (모든 속도)
      if not CC.latActive or self.turn_yield:
        if self.drv_follow and CC.latActive:
          self.turn_release = max(self.turn_release, DRIVER_RELEASE_TIME)
        self.drv_follow, self.drv_follow_t = False, 0.0
      elif not self.drv_follow:
        self.drv_follow_t = self.drv_follow_t + DT_CTRL if (tq > DRIVER_FOLLOW_TORQUE and not assisting) else 0.0
        if self.drv_follow_t >= DRIVER_FOLLOW_TIME:
          self.drv_follow, self.drv_follow_t = True, 0.0
      else:
        self.drv_follow_t = self.drv_follow_t + DT_CTRL if tq < DRIVER_FOLLOW_END_TORQUE and not self.quick_follow else 0.0
        if self.drv_follow_t >= DRIVER_FOLLOW_END_TIME:
          self.drv_follow, self.drv_follow_t = False, 0.0
          self.turn_release = max(self.turn_release, DRIVER_RELEASE_TIME)  # 손 놓은 뒤 모델 각도로 천천히

      # 모델은 20Hz라 목표 각도가 50ms마다 계단처럼 바뀜 → 100Hz로 부드럽게 이어줌.
      # (큰 잔떨림은 modeld가 지연을 보정하면서 곡률을 부드럽게 함)
      # 저속에서는 같은 곡률 잔떨림도 핸들 각도로는 크게 커져서 '두두둑' 하고 계속 미세 조정함 (실차 로그: 20km/h 아래에서
      # 모델 목표가 50ms마다 ±0.5도씩 오락가락). 저속일수록 ① 아주 작은 변화는 무시(유격)하고 ② 더 부드럽게 이어 줌
      v_kph = CS.out.vEgoRaw * 3.6
      if CC.latActive and not self.turn_yield:
        target = actuators.steeringAngleDeg
        if self.drv_follow:
          # 운전자가 돌린 각도를 기준으로, 모델 쪽으로는 살짝만
          act = CS.out.steeringAngleDeg
          hint = 0.0 if self.quick_follow else DRIVER_FOLLOW_HINT
          target = act + float(np.clip(target - act, -hint, hint)) + (help_deg if self.quick_follow else 0.0)
          self.angle_hold = target
        db = float(np.interp(v_kph, LOW_SPEED_KPH, ANGLE_DEADBAND))
        if target > self.angle_hold + db:
          self.angle_hold = target - db
        elif target < self.angle_hold - db:
          self.angle_hold = target + db
        tau = float(np.interp(v_kph, FILTER_SPEED_KPH, ANGLE_FILTER_TAUS))
        if self.turn_release > 0:
          # 회전·개입 직후: 차선 쪽으로 천천히. 빠를 때는 짧게 (오래 늦으면 커브 진입이 밀림)
          tau = max(tau, float(np.interp(v_kph, [20., 60.], [TURN_YIELD_RELEASE_TAU, 0.25])))
        step = DT_CTRL / (tau + DT_CTRL) * (self.angle_hold - self.angle_target_f)
        if self.turn_release > 0:
          step = float(np.clip(step, -TURN_YIELD_RELEASE_RATE * DT_CTRL, TURN_YIELD_RELEASE_RATE * DT_CTRL))
        self.angle_target_f += step
        # 핸들 풀림 막지 않기
        act = CS.out.steeringAngleDeg
        tgt = actuators.steeringAngleDeg
        # 명령→모델 목표 방향으로 실제 핸들이 명령보다 앞서 있고, 목표를 많이 넘어서지 않았으면 (목표에 닿은 뒤
        # 명령이 따라올 때까지도 포함: 명령은 초당 50도로만 움직여서, 그 사이 힘이 돌아오면 핸들을 다시 끌어당김)
        d = 1.0 if tgt >= self.apply_angle_last else -1.0
        self.unwind = (CS.out.vEgoRaw < UNWIND_SPEED and d * (act - self.apply_angle_last) > UNWIND_GAP and
                       d * (tgt - act) > -UNWIND_GAP)
        if self.unwind:
          self.angle_target_f = act
          self.angle_hold = act
      else:
        self.unwind = False
        self.angle_target_f = CS.out.steeringAngleDeg + (help_deg if self.turn_yield else 0.0)  # 양보 중엔 운전자가 돌린 각도를 그대로 따라감 (버티지 않음)
        self.angle_hold = CS.out.steeringAngleDeg
      rate = float(np.interp(v_kph, ANGLE_RATE_KPH, ANGLE_RATE_BY_SPEED))
      if self.params.ANGLE_LIMITS.MAX_ANGLE_RATE != rate:
        self.params.ANGLE_LIMITS = replace(CarControllerParams.ANGLE_LIMITS, MAX_ANGLE_RATE=rate)
      self.apply_angle_last = apply_steer_angle_limits_vm(self.angle_target_f, self.apply_angle_last, CS.out.vEgoRaw,
                                                          CS.out.steeringAngleDeg, CC.latActive, self.params, self.VM)
      # 조향 힘(토크 비율): 당근파일럿처럼 운전자가 확실히 돌리면 천천히 낮추고, 손을 놓으면 서서히 회복.
      # 손만 얹어도 토크가 100~300 나와서 순간값으로 판단하면 힘이 수시로 빠졌다 들어왔다 함
      if CC.latActive:
        if self.turn_yield:
          low = min(SHARP_YIELD_GAIN, self.angle_gain) if self.sharp_yield else TURN_YIELD_GAIN
          if help_deg and not self.sharp_yield:
            low = float(np.interp(abs(help_deg), [0., HELP_LEAD], [TURN_YIELD_GAIN, HELP_YIELD_GAIN]))
          if self.angle_gain < low:
            self.angle_gain = min(self.angle_gain + self.params.ANGLE_TORQUE_GAIN_UP, low)
          else:
            self.angle_gain = max(self.angle_gain - TURN_YIELD_GAIN_DOWN, low)
        elif self.unwind:
          keep = float(np.interp(abs(actuators.steeringAngleDeg), UNWIND_KEEP_ANGLE, UNWIND_KEEP_GAIN))
          self.angle_gain = max(self.angle_gain - UNWIND_GAIN_DOWN, min(keep, self.angle_gain))
        elif self.quick_follow:
          low = float(np.interp(max(abs(actuators.steeringAngleDeg), abs(wheel)), QUICK_GAIN_ANGLE, QUICK_GAIN))
          self.angle_gain = max(self.angle_gain - QUICK_GAIN_DOWN, min(low, self.angle_gain))
        elif assisting:
          # 같이 돌리는 중: 힘을 빼지 않음 (빠져 있었으면 평소처럼 회복)
          max_gain = float(np.interp(v_kph, GAIN_SPEED_KPH, GAIN_BY_SPEED))
          self.angle_gain = min(self.angle_gain + self.params.ANGLE_TORQUE_GAIN_UP, max_gain)
        elif tq > ANGLE_OVERRIDE_TORQUE:
          self.angle_gain = max(self.angle_gain - self.params.ANGLE_TORQUE_GAIN_DOWN, self.params.ANGLE_TORQUE_GAIN_OVERRIDE)
        elif tq < ANGLE_OVERRIDE_TORQUE * 0.6:
          # 저속은 조향 힘을 낮춰 덜 딱딱하게 (사람처럼 느슨하게 잡음, 운전자가 끼어들기도 쉬움)
          max_gain = float(np.interp(v_kph, GAIN_SPEED_KPH, GAIN_BY_SPEED))
          gain_up = TURN_YIELD_RELEASE_GAIN_UP if (self.turn_release > 0 and v_kph < 40.) else self.params.ANGLE_TORQUE_GAIN_UP
          if self.quick_gain_up > 0.0:
            gain_up = self.quick_gain_up
            if self.angle_gain + gain_up >= max_gain:
              self.quick_gain_up = 0.0
          if self.angle_gain > max_gain:
            self.angle_gain = max(self.angle_gain - self.params.ANGLE_TORQUE_GAIN_UP, max_gain)
          else:
            self.angle_gain = min(self.angle_gain + gain_up, max_gain)
      else:
        self.angle_gain = max(self.angle_gain - self.params.ANGLE_TORQUE_GAIN_DOWN, 0.0)

    self.apply_torque_last = apply_torque

    # accel + longitudinal
    accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    stopping = actuators.longControlState == LongCtrlState.stopping
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)

    can_sends = []

    # *** common hyundai stuff ***

    # tester present - w/ no response (keeps relevant ECU disabled)
    if self.frame % 100 == 0 and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) and self.CP.openpilotLongitudinalControl:
      # for longitudinal control, either radar or ADAS driving ECU
      addr, bus = 0x7d0, self.CAN.ECAN if self.CP.flags & HyundaiFlags.CANFD else 0
      if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, self.CAN.ECAN
      can_sends.append(make_tester_present_msg(addr, bus, suppress_response=True))

      # for blinkers
      if self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
        can_sends.append(make_tester_present_msg(0x7b1, self.CAN.ECAN, suppress_response=True))

    # Delay the cancel button send so the brake can disengage factory SCC first.
    # Reset whenever openpilot is no longer requesting cancel.
    self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

    # *** CAN/CAN FD specific ***
    if self.CP.flags & HyundaiFlags.CANFD:
      can_sends.extend(self.create_canfd_msgs(apply_steer_req, apply_torque, set_speed_in_units, accel,
                                              stopping, hud_control, CS, CC))
    else:
      # Hold torque with induced temporary fault when cutting the actuation bit
      # FIXME: we don't use this with CAN FD?
      torque_fault = CC.latActive and not apply_steer_req

      can_sends.extend(self.create_can_msgs(apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel,
                                            stopping, hud_control, actuators, CS, CC))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    if self.angle_control:
      new_actuators.steeringAngleDeg = self.apply_angle_last
    new_actuators.accel = accel

    self.frame += 1
    return new_actuators, can_sends

  def create_can_msgs(self, apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel, stopping, hud_control, actuators, CS, CC):
    can_sends = []

    # HUD messages
    sys_warning, sys_state, left_lane_warning, right_lane_warning = process_hud_alert(CC.enabled, self.car_fingerprint,
                                                                                      hud_control)

    can_sends.append(hyundaican.create_lkas11(self.packer, self.frame, self.CP, apply_torque, apply_steer_req,
                                              torque_fault, CS.lkas11, sys_warning, sys_state, CC.enabled,
                                              hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                              left_lane_warning, right_lane_warning))

    # Button messages
    if not self.CP.openpilotLongitudinalControl:
      if self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
        can_sends.append(hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.CANCEL, self.CP))
      elif CC.cruiseControl.resume:
        # send resume at a max freq of 10Hz
        if (self.frame - self.last_button_frame) * DT_CTRL > 0.1:
          # send 25 messages at a time to increases the likelihood of resume being accepted
          can_sends.extend([hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.RES_ACCEL, self.CP)] * 25)
          if (self.frame - self.last_button_frame) * DT_CTRL >= 0.15:
            self.last_button_frame = self.frame

    if self.frame % 2 == 0 and self.CP.openpilotLongitudinalControl:
      # TODO: unclear if this is needed
      jerk = 3.0 if actuators.longControlState == LongCtrlState.pid else 1.0
      use_fca = self.CP.flags & HyundaiFlags.USE_FCA.value
      can_sends.extend(hyundaican.create_acc_commands(self.packer, CC.enabled, accel, jerk, int(self.frame / 2),
                                                      hud_control, set_speed_in_units, stopping,
                                                      CC.cruiseControl.override, use_fca, self.CP))

    # 20 Hz LFA MFA message
    if self.frame % 5 == 0 and self.CP.flags & HyundaiFlags.SEND_LFA.value:
      can_sends.append(hyundaican.create_lfahda_mfc(self.packer, CC.enabled))

    # 5 Hz ACC options
    if self.frame % 20 == 0 and self.CP.openpilotLongitudinalControl:
      can_sends.extend(hyundaican.create_acc_opt(self.packer, self.CP))

    # 2 Hz front radar options
    if self.frame % 50 == 0 and self.CP.openpilotLongitudinalControl:
      can_sends.append(hyundaican.create_frt_radar_opt(self.packer))

    return can_sends

  def create_canfd_msgs(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC):
    can_sends = []

    lka_steering = self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG
    lka_steering_long = lka_steering and self.CP.openpilotLongitudinalControl

    # steering control
    can_sends.extend(hyundaicanfd.create_steering_messages(self.packer, self.CP, self.CAN, CC.enabled, apply_steer_req, apply_torque))
    # 준파일럿: 각도 조향 (카메라의 LFA_ALT는 판다가 막고, 오픈파일럿이 대신 보냄)
    if self.angle_control and CS.lfa_alt is not None:
      self.lfa_alt_counter = (self.lfa_alt_counter + 1) % 256
      can_sends.append(hyundaicanfd.create_lfa_alt(self.packer, self.CAN, CS.lfa_alt, self.lfa_alt_counter, CC.latActive,
                                                   self.apply_angle_last, self.angle_gain))
      # 조향장치 상태를 카메라로 전달 (진짜 MDPS는 판다가 카메라 쪽으로 못 가게 막음)
      for mdps in CS.mdps_frames:
        can_sends.append(hyundaicanfd.create_mdps_to_camera(self.packer, self.CAN, mdps, CS.lfa_alt))
      # 계기판에 오픈파일럿이 인식한 차선 표시 (카메라 원본은 판다가 막고 바꾼 값으로 대신 보냄)
      for ccnc in CS.ccnc_frames:
        can_sends.append(hyundaicanfd.create_ccnc_display(self.packer, self.CAN, ccnc, CC.latActive, CC.hudControl,
                                                          CS.out.leftBlinker, CS.out.rightBlinker, (self.frame // 50) % 2 == 0,
                                                          int(getattr(CC.cruiseControl, "junpilotClusterTest", 0)), CC.enabled))

    # prevent LFA from activating on LKA steering cars by sending "no lane lines detected" to ADAS ECU
    if self.frame % 5 == 0 and lka_steering:
      can_sends.append(hyundaicanfd.create_suppress_lfa(self.packer, self.CAN, CS.lfa_block_msg,
                                                        self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT))

    # LFA and HDA icons
    # 준파일럿 (각도 조향): 카메라가 보낸 값을 그대로 복사하고 LFA 아이콘만 실제 조향 상태로
    # (직접 만들면 HDA·단속 표시용 다른 값이 0이 되고, LFA를 꺼도 아이콘이 켜져 있었음)
    if self.CP.flags & HyundaiFlags.ANGLE_CONTROL:
      for frame in CS.lfahda_frames:
        can_sends.append(hyundaicanfd.create_lfahda_copy(self.packer, self.CAN, frame, CC.enabled))
    elif self.frame % 5 == 0 and (not lka_steering or lka_steering_long):
      can_sends.append(hyundaicanfd.create_lfahda_cluster(self.packer, self.CAN, CC.enabled))

    # blinkers
    if lka_steering and self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
      can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))

    if self.CP.openpilotLongitudinalControl and self.jp_pv5:
      # 준파일럿 PV5 롱컨: 카메라 SCC_CONTROL 복사 + 가속만 교체, 카메라 제동은 그대로 통과. 카메라의 0x160(AEB 설정)은 건드리지 않음
      if self.frame % 2 == 0 and CS.cruise_info:
        self.jp_acc_counter = (self.jp_acc_counter + 1) % 256
        msg, sent_accel, self.jp_cam_brake = hyundaicanfd.create_pv5_acc_control(
          self.packer, self.CAN, CS.cruise_info, self.jp_acc_counter, CC.enabled and CC.longActive, self.accel_last, accel,
          stopping, CC.cruiseControl.override, set_speed_in_units, hud_control, passing=self.jp_cam_brake)
        can_sends.append(msg)
        self.accel_last = sent_accel if CC.enabled and CC.longActive else 0.0
    elif self.CP.openpilotLongitudinalControl:
      if lka_steering:
        can_sends.extend(hyundaicanfd.create_adrv_messages(self.packer, self.CAN, self.frame))
      else:
        can_sends.extend(hyundaicanfd.create_fca_warning_light(self.packer, self.CAN, self.frame))
      if self.frame % 2 == 0:
        can_sends.append(hyundaicanfd.create_acc_control(self.packer, self.CAN, CC.enabled, self.accel_last, accel, stopping, CC.cruiseControl.override,
                                                         set_speed_in_units, hud_control))
        self.accel_last = accel
    else:
      # button presses
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
        # cruise cancel
        if CC.cruiseControl.cancel:
          # Here we send ACC message to cancel, not buttons. Don't delay
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            can_sends.append(hyundaicanfd.create_acc_cancel(self.packer, self.CP, self.CAN, CS.cruise_info))
            self.last_button_frame = self.frame
          elif self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.CANCEL))
            self.last_button_frame = self.frame

        # cruise standstill resume
        elif CC.cruiseControl.resume:
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            # TODO: resume for alt button cars
            pass
          else:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.RES_ACCEL))
            self.last_button_frame = self.frame

      # 준파일럿: 순정 크루즈 설정속도를 목표값으로 맞춤 (취소/재개 버튼을 보낼 때는 쉼). PV5는 아래 0x10B 블록에서
      elif not self.jp_pv5 and not (self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
        busy = CC.cruiseControl.cancel or CC.cruiseControl.resume
        btn = self.jp_buttons.update(0.0 if busy or not CC.enabled else CC.cruiseControl.junpilotTargetSpeed,
                                     CS.out.cruiseState.speedCluster or CS.out.cruiseState.speed,
                                     CS.out.cruiseState.enabled, CS.out.cruiseState.standstill,
                                     CS.cruise_buttons[-1] != Buttons.NONE, CS.out.gasPressed or CS.out.brakePressed)
        if btn != Buttons.NONE:
          for _ in range(JP_BURST):
            can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, btn))
          self.last_button_frame = self.frame

    # 준파일럿 (PV5): 버튼은 0x10B. 차간거리 맞추기가 먼저, 그다음 설정속도 맞추기.
    # 12/21: 예전엔 이 블록이 '순정 크루즈일 때(롱컨 아님)'에만 돌아서, 롱컨에서는 차간거리 맞추기도
    # 카메라 정차 유지 풀기(RES)도 한 번도 실행되지 않았음 → 정차 유지 풀기만 롱컨에서도 돌게 밖으로 뺌.
    # 롱컨에서 차간거리 맞추기·설정속도 맞추기는 지금처럼 하지 않음 (차간거리 맞추기는 실차 확인 전, 오파가 카메라 단계를
    # 따라가는 기능과 서로 되먹임할 수 있어서 따로 다룸)
    if self.jp_pv5 and CS.pv5_btn_msg is not None:
      op_long = self.CP.openpilotLongitudinalControl
      busy = CC.cruiseControl.cancel or CC.cruiseControl.resume
      driver_btn = CS.cruise_buttons[-1]
      btn = Buttons.NONE
      if not op_long and self.jp_gap.update(int(getattr(CC.cruiseControl, "junpilotGap", 0)), int(CS.out.junpilotCruiseGap),
                            (CS.out.cruiseState.enabled or self.CP.openpilotLongitudinalControl) and CC.enabled and not busy,
                            driver_btn == GAP_BUTTON, op_long=self.CP.openpilotLongitudinalControl):
        btn = GAP_BUTTON
      speed_btn = Buttons.NONE
      if not op_long:
        speed_btn = self.jp_buttons.update(0.0 if busy or not CC.enabled else CC.cruiseControl.junpilotTargetSpeed,
                                           CS.out.cruiseState.speedCluster or CS.out.cruiseState.speed,
                                           CS.out.cruiseState.enabled, CS.out.cruiseState.standstill,
                                           driver_btn != Buttons.NONE, CS.out.gasPressed or CS.out.brakePressed)
      if btn == Buttons.NONE:
        btn = speed_btn
      # 정차 후 앞차 출발: 순정 SCC가 멈춰 있으면 RES+를 대신 눌러줌 (0.3초 간격)
      # PV5 롱컨은 cruiseState.standstill을 늘 False로 두므로, 카메라 '정차 유지'를 직접 보고 판단:
      # 오파가 출발하려 하거나 이미 움직이는데 카메라가 아직 정차 유지면 RES로 풀어 줌 (계기판 메시지 제거).
      # 정차 유지 중 RES는 설정속도를 바꾸지 않음. 한 번 정차에 최대 10번, 운전자가 버튼·페달을 쓰면 쉼
      going = CC.enabled and (CS.out.vEgo > 0.5 or CC.actuators.longControlState == LongCtrlState.pid or
                              CC.actuators.longControlState == LongCtrlState.starting)
      # 롱컨에서는 판다가 카메라 '정차 유지' 비트(CRUISE_STANDSTILL)가 켜졌을 때만 RES를 통과시키므로 같은 기준으로 판단
      cam_hold = CS.jp_cam_standstill if op_long else CS.jp_cam_hold
      if not cam_hold or not CC.enabled:
        self.jp_hold_tries = 0
      cam_hold_res = (cam_hold and going and self.jp_hold_tries < 10 and driver_btn == Buttons.NONE and
                      not (CS.out.gasPressed or CS.out.brakePressed))
      if cam_hold_res and self.frame - self.jp_resume_frame >= 50:
        btn = Buttons.RES_ACCEL
        self.jp_resume_frame = self.frame
        self.jp_hold_tries += 1
      elif cam_hold_res:
        btn = Buttons.NONE  # 정차 유지를 푸는 동안 설정속도 맞추기 버튼은 쉼
      if CC.cruiseControl.resume and CS.out.cruiseState.standstill:
        btn = Buttons.NONE
        if self.frame - self.jp_resume_frame >= 30:
          btn = Buttons.RES_ACCEL
          self.jp_resume_frame = self.frame
      if btn != Buttons.NONE and len(self.jp_btn_queue) < 2:
        self.jp_btn_queue.append(btn)
      can_sends.extend(self._pv5_press(CS))

    return can_sends
