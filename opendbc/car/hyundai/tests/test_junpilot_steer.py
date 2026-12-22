"""준파일럿 PV5 각도 조향: 급커브 양보, 커브를 나올 때 핸들 풀림을 붙잡지 않기 (12/11 사용자 보고)."""
from types import SimpleNamespace as NS

from opendbc.car import structs
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC


class Sim:
  def __init__(self):
    CP = CarInterface.get_non_essential_params(CAR.KIA_PV5)
    self.cc = CarController(DBC[CP.carFingerprint], CP)

  def step(self, tgt, wheel, tq, kph=20., blink=False):
    CC = structs.CarControl()
    CC.latActive = CC.enabled = True
    CC.actuators.steeringAngleDeg = tgt
    out = structs.CarState()
    out.steeringAngleDeg, out.steeringTorque, out.vEgoRaw, out.vEgo, out.leftBlinker = wheel, tq, kph / 3.6, kph / 3.6, blink
    try:
      self.cc.update(CC, NS(out=out, lfa_alt=None), 0)
    except Exception:  # 조향 계산 뒤 CAN 만드는 부분은 이 시험에서 안 봄
      pass
    c = self.cc
    return c.apply_angle_last, c.angle_gain, c.turn_yield, c.unwind


def hairpin(sim):
  for _ in range(300):
    sim.step(0, 0, 0)
  w = 0.
  for _ in range(300):
    a = sim.step(119.9, w, 20)[0]
    w += (a - w) * 0.1
  for _ in range(100):
    w = min(w + 1.0, 160.)
    r = sim.step(119.9, w, 120)
  return w, r


def test_sharp_curve_yields_without_blinker():
  _, (_, gain, yielded, _) = hairpin(Sim())
  # 운전자가 한계(120도)보다 안쪽으로 더 돌리면 넘김. 12/22부터 힘은 85까지만 빼고(손 놓아도 안 튐) 명령각이 핸들을 따라감
  assert yielded and 60 < gain <= 86


def test_exit_does_not_hold_wheel_until_command_catches_up():
  sim = Sim()
  w, _ = hairpin(sim)
  for _ in range(200):
    a, g, _, _ = sim.step(5, w, 0)
    w = max(w - 3.0, 5.)
    if w == 5. and a > 15.:
      assert g <= 10.  # 명령이 아직 큰 각도에 있으면 힘을 거의 빼 둠 (다시 끌어당기지 않음)


def test_normal_and_highway_curves_unchanged():
  for kph, tgt in ((20., 45.), (80., 20.)):
    sim = Sim()
    for _ in range(300):
      sim.step(0, 0, 0, kph)
    w, flags = 0., 0
    for _ in range(500):
      a, g, y, u = sim.step(tgt, w, 30, kph)
      w += (a - w) * 0.1
      flags += y + u
    assert flags == 0 and g > 150


def test_driver_helping_keeps_force():
  """12/13: 오파가 돌리려는 쪽으로 운전자가 거들면 넘기지 않고 같이 돌림."""
  for kph in (15., 25., 40.):
    sim = Sim()
    for _ in range(300):
      sim.step(0, 0, 0, kph)
    w, min_gain, yielded = 0., 999., False
    for i in range(300):
      tgt = min(i * 1.0, 170.)  # 급커브: 목표가 빠르게 커지고 신호 한계(120도)도 넘음
      a, g, y, _ = sim.step(tgt, w, 450, kph)  # 운전자도 같은 쪽으로 세게 돌림
      w += (a - w) * 0.15
      if i > 30:
        min_gain, yielded = min(min_gain, g), yielded or y
    assert not yielded and not sim.cc.drv_follow and min_gain > 140, (kph, min_gain)


def test_driver_opposing_still_yields():
  sim = Sim()
  for _ in range(300):
    sim.step(0, 0, 0)
  w = 0.
  for _ in range(150):
    a, g, _, _ = sim.step(40., w, 0)
    w += (a - w) * 0.15
  for _ in range(100):
    a, g, _, _ = sim.step(40., w, -450)  # 반대로 돌림
  assert sim.cc.drv_follow and g < 100


def test_low_speed_turns_faster_highway_unchanged():
  for kph, lo, hi in ((10., 1.1, 1.21), (80., 0.0, 0.51)):
    sim = Sim()
    for _ in range(200):
      sim.step(0, 0, 0, kph)
    prev = sim.step(0, 0, 0, kph)[0]
    steps = []
    for _ in range(20):
      a = sim.step(90., prev, 0, kph)[0]
      steps.append(a - prev)
      prev = a
    assert lo <= max(steps) <= hi, (kph, max(steps))


def test_driver_helping_when_command_keeps_up_keeps_force_moderate_torque():
  # 명령각이 핸들을 따라가고 있으면(뒤처지지 않으면) 토크가 커도 같이 돌림 (12/13 동작 유지)
  sim = Sim()
  for _ in range(300):
    sim.step(0, 0, 0, 25.)
  w, gains = 0., []
  for i in range(200):                       # 목표(60도)에 닿기 전까지 = 아직 오파가 더 돌리려는 동안
    a, g, y, _ = sim.step(min(i * 0.3, 60.), w, 700, 25.)
    w += (a - w) * 0.15
    if i > 50:
      gains.append(g)
  assert min(gains) > 140


def _replay_left_turn_1215():
  import json
  import os
  d = json.load(open(os.path.join(os.path.dirname(__file__), "pv5_left_turn_1215.json")))
  CP = CarInterface.get_non_essential_params(CAR.KIA_PV5)
  c = CarController(DBC[CP.carFingerprint], CP)
  res = []
  for tgt, lat, en, ccl, ccr, wheel, tq, v, lb, rb, gas, brake in d["rows"]:
    CC = structs.CarControl()
    CC.latActive, CC.enabled, CC.leftBlinker, CC.rightBlinker = bool(lat), bool(en), bool(ccl), bool(ccr)
    CC.actuators.steeringAngleDeg = tgt
    out = structs.CarState()
    out.steeringAngleDeg, out.steeringTorque, out.vEgoRaw, out.vEgo = wheel, tq, v, v
    out.leftBlinker, out.rightBlinker, out.gasPressed, out.brakePressed = bool(lb), bool(rb), bool(gas), bool(brake)
    try:
      c.update(CC, NS(out=out, lfa_alt=None), 0)
    except Exception:
      pass
    res.append((wheel, tq, c.apply_angle_last, c.angle_gain))
  return res


def test_real_log_left_turn_1215_not_held():
  """실제 로그 재생: 운전자가 왼쪽으로 세게(300 넘게) 돌리는데 명령각이 핸들보다 1.5도 넘게 뒤처진 채로
  힘이 세게(120 넘게) 남아 있는 순간이 0.3초 넘게 이어지면 안 됨 (= 핸들을 뒤로 붙잡음)."""
  res = _replay_left_turn_1215()
  run, worst = 0, 0
  for wheel, tq, cmd, gain in res:
    held = tq > 300 and wheel - cmd > 1.5 and gain > 120
    run = run + 1 if held else 0
    worst = max(worst, run)
  assert worst <= 30, worst


def _replay_ramp_1222(closed):
  """12/22 10:27 램프 실제 로그. closed=True 면 핸들은 로그 대신 단순 모형(로그의 힘-각도 관계에 맞춤)으로 움직임."""
  import json
  import os
  rows = json.load(open(os.path.join(os.path.dirname(__file__), "pv5_ramp_1222.json")))["rows"]
  sim = Sim()
  c, w, res = sim.cc, rows[0][2], []
  c.angle_gain, c.apply_angle_last, c.angle_target_f, c.angle_hold = 210., w, w, w
  for tgt, _lat, wheel, tq, v, lb, rb in rows:
    cur = w if closed else wheel
    a, g, y, _ = sim.step(tgt, cur, tq, v * 3.6, bool(lb or rb))
    k = 0.127 * g
    w += (k * a / (1. + k) - w) * 0.1
    res.append((tgt, cur, g, y))
  return res


def test_real_log_ramp_1222_keeps_force():
  """핸들 80~111도 램프: 커브 반발력·얹은 손만으로 핸들을 넘겨 힘이 빠지면(213→8) 핸들이 튀어 풀림."""
  for closed in (False, True):
    res = _replay_ramp_1222(closed)[100:]
    assert not any(y for *_, y in res) and min(g for _, _, g, _ in res) > 80
  assert max(abs(t - w) for t, w, _, _ in res) < 12  # 모형: 목표를 계속 따라감 (고치기 전 41도)


def _hold_ramp(sim, tgt=100., kph=30.):
  for _ in range(300):
    sim.step(0, 0, 0, kph)
  w = 0.
  for i in range(400):
    a = sim.step(min(i * 0.5, tgt), w, 0, kph)[0]
    w += (a - w) * 0.15
  return w


def test_sharp_curve_light_outward_torque_keeps_force_but_strong_yields():
  for sign in (1., -1.):
    sim = Sim()
    w = sign * abs(_hold_ramp(sim, 100. * sign) if sign > 0 else _hold_neg(sim))
    for _ in range(200):
      a, g, y, _ = sim.step(100. * sign, w, -200. * sign, 30.)  # 바깥쪽 반발력·얹은 손
    assert not y and g > 150, (sign, g)
    for _ in range(100):
      a, g, y, _ = sim.step(100. * sign, w, -450. * sign, 30.)  # 확실히 바깥쪽으로 돌림
    assert sim.cc.drv_follow and g < 100


def _hold_neg(sim):
  for _ in range(300):
    sim.step(0, 0, 0, 30.)
  w = 0.
  for i in range(400):
    a = sim.step(max(-i * 0.5, -100.), w, 0, 30.)[0]
    w += (a - w) * 0.15
  return w


def test_unwind_mid_curve_keeps_some_force():
  """커브 한가운데서 목표가 조금 풀릴 때 힘을 다 빼면 안 됨 (직선으로 나올 때만 다 뺌)."""
  sim = Sim()
  w = _hold_ramp(sim)
  low, n = 999., 0
  for i in range(25):  # 목표가 60도로 줄고 핸들이 명령각(초당 90도)보다 빨리 풀림
    _, g, _, u = sim.step(60., max(w - i * 1.6, 60.), 0, 30.)
    low, n = min(low, g if u else 999.), n + u
  assert n >= 12 and 80 <= low < 100, (n, low)
