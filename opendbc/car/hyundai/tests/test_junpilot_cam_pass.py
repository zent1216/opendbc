"""준파일럿 PV5 롱컨: 카메라(순정 크루즈) 감속을 대신 보내는 조건."""
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car.hyundai import hyundaicanfd

HUD = SimpleNamespace(leadDistanceBars=1)


def send(cam_a, ours, passing=False, enabled=True):
  packer = CANPacker("hyundai_canfd_generated")
  cam = {"aReqValue": cam_a, "aReqRaw": cam_a, "CRUISE_STANDSTILL": 0}
  _, sent, passed = hyundaicanfd.create_pv5_acc_control(packer, SimpleNamespace(ECAN=0), cam, 0,
                                                         enabled, ours, ours, False, False, 98, HUD, passing=passing)
  return sent, passed


def test_small_camera_decel_is_ignored():
  # 예전엔 -0.05만 돼도 순정 값을 보냈음 → 오파 가속과 번갈아 나가 울컥거림
  assert send(-0.1, 1.0) == (1.0, False)
  assert send(-0.8, 0.0)[1] is False


def test_clear_camera_braking_passes():
  sent, passed = send(-1.5, 0.0)
  assert passed and abs(sent + 1.5) < 0.01


def test_not_passed_when_openpilot_brakes_similarly():
  assert send(-1.5, -1.4)[1] is False


def test_hysteresis_while_passing():
  assert send(-0.7, 0.0, passing=True)[1] is True
  assert send(-0.3, 0.0, passing=True)[1] is False


def test_disabled_only_strong_brake_passes():
  assert send(-1.0, 0.0, enabled=False)[1] is False
  assert send(-2.5, 0.0, enabled=False)[1] is True
