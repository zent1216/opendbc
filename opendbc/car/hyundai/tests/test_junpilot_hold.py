"""준파일럿 PV5 롱컨: 오파가 출발했는데 순정 카메라가 '정차 유지'로 남아 계기판 메시지가 안 사라지던 문제 (12/12 영상)."""
from unittest import mock

from opendbc.car import structs
import opendbc.car.hyundai.carcontroller as cc_mod
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC, Buttons

LCS = structs.CarControl.Actuators.LongControlState


def run(frames, hold, v, lcs=LCS.pid, enabled=True, gas=False, op_long=False, standstill=None):
  """hold: 카메라 '정차 유지'(ACCMode 3 또는 CRUISE_STANDSTILL), standstill: CRUISE_STANDSTILL 비트만 (기본은 hold와 같음)."""
  CP = CarInterface.get_non_essential_params(CAR.KIA_PV5)
  CP.openpilotLongitudinalControl = op_long
  cc = CarController(DBC[CP.carFingerprint], CP)
  sent = []
  cc._pv5_press = lambda CS: []  # 실제 CAN 만들기는 이 시험에서 안 봄 (큐에 들어간 버튼만 확인)
  for _ in range(frames):
    CC = structs.CarControl()
    CC.enabled = CC.longActive = enabled
    CC.actuators.longControlState = lcs
    out = structs.CarState()
    out.vEgo = out.vEgoRaw = v
    out.gasPressed = gas
    CS = mock.MagicMock()
    CS.out, CS.jp_cam_hold, CS.cruise_buttons, CS.lfahda_frames = out, hold, [Buttons.NONE], []
    CS.jp_cam_standstill = hold if standstill is None else standstill
    CS.is_metric, CS.buttons_counter = True, 0
    cc.jp_btn_queue.clear()
    fake = mock.MagicMock()
    fake.create_pv5_acc_control.return_value = (mock.MagicMock(), 0.0, False)
    with mock.patch.object(cc_mod, "hyundaicanfd", fake):
      try:
        cc.update(CC, CS, 0)
      except Exception:  # 뒷부분(액추에이터 기록)은 가짜 CS로 못 감 → frame도 직접 올림
        cc.frame += 1
    sent += [b for b in cc.jp_btn_queue if b == Buttons.RES_ACCEL]
  return len(sent)


def test_res_pressed_when_moving_but_camera_still_holds():
  n = run(300, hold=True, v=15.)
  assert 3 <= n <= 10


def test_no_res_when_camera_not_holding_or_stopped_or_driver_on_pedal():
  assert run(300, hold=False, v=15.) == 0
  assert run(300, hold=True, v=0., lcs=LCS.stopping) == 0
  assert run(300, hold=True, v=15., gas=True) == 0
  assert run(300, hold=True, v=15., enabled=False) == 0


def test_gives_up_after_ten_tries():
  assert run(2000, hold=True, v=15.) == 10


def test_long_res_releases_camera_hold():
  """12/21: 롱컨에서는 이 버튼 블록이 아예 안 돌아 정차 유지가 75초 넘게 남았음 (12/21 로그 046~047)."""
  n = run(300, hold=True, v=15., op_long=True)
  assert 3 <= n <= 10
  assert run(2000, hold=True, v=15., op_long=True) == 10


def test_long_res_only_on_standstill_bit_and_when_going():
  # 판다는 CRUISE_STANDSTILL 비트가 켜졌을 때만 RES를 통과시키므로 ACCMode 3만으로는 누르지 않음
  assert run(300, hold=True, v=15., op_long=True, standstill=False) == 0
  assert run(300, hold=False, v=15., op_long=True) == 0
  assert run(300, hold=True, v=0., lcs=LCS.stopping, op_long=True) == 0
  assert run(300, hold=True, v=15., gas=True, op_long=True) == 0
  assert run(300, hold=True, v=15., enabled=False, op_long=True) == 0


def test_long_never_sends_speed_or_gap_buttons():
  """롱컨에서 설정속도·차간거리 버튼은 지금처럼 보내지 않음 (정차 유지 풀기 RES만)."""
  CP = CarInterface.get_non_essential_params(CAR.KIA_PV5)
  CP.openpilotLongitudinalControl = True
  cc = CarController(DBC[CP.carFingerprint], CP)
  cc._pv5_press = lambda CS: []
  seen = set()
  for _ in range(500):
    CC = structs.CarControl()
    CC.enabled = CC.longActive = True
    CC.actuators.longControlState = LCS.pid
    CC.cruiseControl.junpilotTargetSpeed = 30.
    CC.cruiseControl.junpilotGap = 1
    out = structs.CarState()
    out.vEgo = out.vEgoRaw = 20.
    out.cruiseState.enabled = True
    out.cruiseState.speed = 20.
    out.junpilotCruiseGap = 4
    CS = mock.MagicMock()
    CS.out, CS.jp_cam_hold, CS.jp_cam_standstill, CS.cruise_buttons, CS.lfahda_frames = out, False, False, [Buttons.NONE], []
    CS.is_metric, CS.buttons_counter = True, 0
    cc.jp_btn_queue.clear()
    fake = mock.MagicMock()
    fake.create_pv5_acc_control.return_value = (mock.MagicMock(), 0.0, False)
    with mock.patch.object(cc_mod, "hyundaicanfd", fake):
      try:
        cc.update(CC, CS, 0)
      except Exception:
        cc.frame += 1
    seen |= set(cc.jp_btn_queue)
  assert seen == set()
