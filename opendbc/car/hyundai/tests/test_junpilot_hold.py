"""준파일럿 PV5 롱컨: 오파가 출발했는데 순정 카메라가 '정차 유지'로 남아 계기판 메시지가 안 사라지던 문제 (12/12 영상)."""
from unittest import mock

from opendbc.car import structs
import opendbc.car.hyundai.carcontroller as cc_mod
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC, Buttons

LCS = structs.CarControl.Actuators.LongControlState


def run(frames, hold, v, lcs=LCS.pid, enabled=True, gas=False):
  CP = CarInterface.get_non_essential_params(CAR.KIA_PV5)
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
    CS.is_metric, CS.buttons_counter = True, 0
    cc.jp_btn_queue.clear()
    with mock.patch.object(cc_mod, "hyundaicanfd", mock.MagicMock()):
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
