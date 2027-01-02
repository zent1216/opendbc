"""준파일럿 PV5 각도 조향: 급커브 양보, 커브를 나올 때 핸들 풀림을 붙잡지 않기 (12/11 사용자 보고)."""
from types import SimpleNamespace as NS

from opendbc.car import structs
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC


class Sim:
  def __init__(self, quick=False):
    self.quick = quick
    CP = CarInterface.get_non_essential_params(CAR.KIA_PV5)
    self.cc = CarController(DBC[CP.carFingerprint], CP)

  def step(self, tgt, wheel, tq, kph=20., blink=False):
    CC = structs.CarControl()
    CC.latActive = CC.enabled = True
    CC.actuators.steeringAngleDeg = tgt
    CC.cruiseControl.junpilotQuickYield = self.quick
    CC.cruiseControl.junpilotTurnYieldSpeed = 30. / 3.6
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


def _replay_ramp_1222(closed, quick=False):
  """12/22 10:27 램프 실제 로그. closed=True 면 핸들은 로그 대신 단순 모형(로그의 힘-각도 관계에 맞춤)으로 움직임."""
  import json
  import os
  rows = json.load(open(os.path.join(os.path.dirname(__file__), "pv5_ramp_1222.json")))["rows"]
  sim = Sim(quick)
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


# ── 빠른 양보 (12/27) ──
def _wheel(w, a, g, tq):
  """단순 핸들 모형: 조향 힘(k)이 명령각으로, 복원력이 0도로, 운전자 토크가 그 방향으로 당김."""
  k = 0.127 * g
  return w + ((k * a + 0.35 * tq) / (1. + k) - w) * 0.1


def _settle(sim, tgt, kph, n=500):
  w = 0.
  for i in range(n):
    a, g, *_ = sim.step(tgt * min(i / 200., 1.), w, 0, kph)
    w = _wheel(w, a, g, 0)
  return w


def test_share_follows_push_in_proportion():
  """살짝 밀면 조금, 세게 밀면 바로 다 넘김. 설정을 끈 것보다 더 잘 움직임."""
  res = {}
  for quick in (False, True):
    for tq in (100, 220, 400):
      sim = Sim(quick)
      w = _settle(sim, 0., 50.)
      for _ in range(100):
        a, g, *_ = sim.step(0., w, tq, 50.)
        w = _wheel(w, a, g, tq)
      res[quick, tq] = (w, g, sim.cc.share)
  assert res[True, 100][2] == 0. and res[True, 100][1] > 200, res
  assert 0.1 < res[True, 220][2] < 0.8 and res[True, 220][1] > 90, res      # 오파도 계속 조향
  assert res[True, 400][2] > 0.95 and res[True, 400][1] < 86, res   # 크게 꺾이면 85까지만 뺌
  assert res[True, 400][0] > res[False, 400][0] * 1.3, res


def test_share_comes_back_right_after_release():
  """2027-01-02 사용자: 살짝 건드리면 주도권을 다 줘 버리고 거의 내가 돌린다."""
  for kph in (25., 45., 80.):
    sim = Sim(True)
    w = _settle(sim, 0., kph)
    for _ in range(60):
      a, g, *_ = sim.step(0., w, 400, kph)
      w = _wheel(w, a, g, 400)
    peak = w
    for _ in range(100):      # 손을 얹은 채(토크 90) 힘만 뺌
      a, g, *_ = sim.step(0., w, 90, kph)
      w = _wheel(w, a, g, 90)
    assert g > 150 and w < peak * 0.35, (kph, g, w, peak)


def test_share_return_is_smooth():
  """돌려받을 때 핸들이 튀지 않음 (초당 45도 아래), 지나치지도 않음."""
  for kph, tq in ((15., 450), (40., 450), (80., 400)):
    sim = Sim(True)
    w = _settle(sim, 0., kph)
    for _ in range(150):
      a, g, *_ = sim.step(0., w, tq, kph)
      w = min(_wheel(w, a, g, tq), 25.)
    fastest, low = 0., 99.
    for i in range(300):
      t = tq * max(1. - i / 30., 0.)
      a0 = sim.cc.apply_angle_last
      a, g, *_ = sim.step(0., w, t, kph)
      if not sim.cc.unwind:   # 핸들이 저절로 풀리는 걸 그대로 따라가는 중은 제외
        fastest = max(fastest, (a0 - a) * 100.)   # 돌아가는 쪽만 (밀 때 따라가는 건 빨라도 됨)
      w = _wheel(w, a, g, t)
      low = min(low, w)
    assert fastest < 45. and low > -1.5 and abs(w) < 1.5 and g > 140, (kph, fastest, low, w, g)


def test_share_ignores_resting_hands():
  for kph, tgt, tq in ((100., 0., 130), (100., 8., -200), (60., 20., -220), (30., 60., -250), (40., 0., -120)):
    sim = Sim(True)
    w = _settle(sim, tgt, kph)
    lowest = 999.
    for _ in range(500):  # 손 무게·반발력이 5초 이어짐
      a, g, *_ = sim.step(tgt, w, tq, kph)
      w, lowest = _wheel(w, a, g, tq), min(lowest, g)
    assert lowest > 140, (kph, tgt, tq, lowest)


def test_share_does_not_oscillate():
  """토크가 기준 근처에서 흔들려도 줬다 뺏기를 되풀이하지 않음 (조향 힘이 조금만 출렁임)."""
  sim = Sim(True)
  w, gs = _settle(sim, 0., 45.), []
  for i in range(600):
    tq = 225 + (50 if i % 20 < 10 else -50)
    a, g, *_ = sim.step(0., w, tq, 45.)
    w = _wheel(w, a, g, tq)
    gs.append(g)
  assert max(gs[200:]) - min(gs[200:]) < 60, (min(gs[200:]), max(gs[200:]))


def test_low_speed_blinker_turn_not_grabbed_back():
  sim = Sim(True)
  w, given, back = _settle(sim, 0., 15.), False, 0
  for i in range(500):
    tq = 260 if i % 130 < 80 else 20   # 돌리는 중 0.5초씩 힘이 약해짐
    a, g, y, _ = sim.step(5., w, tq, 15., True)
    w = _wheel(w, a, g, 0) if tq < 100 else min(w + 0.5, 200.)
    back += given and not y
    given = given or y
  assert given and back == 0


def test_help_never_runs_away():
  """보태는 힘은 운전자 토크가 있을 때만, 최대 1.5도 앞서기만. 손을 놓으면 더 돌지 않음."""
  for kph in (10., 25., 40., 80.):
    sim = Sim(True)
    w = _settle(sim, 0., kph)
    for _ in range(300):
      a, g, *_ = sim.step(0., w, 300, kph, kph < 30)
      assert a - w < 3.5, (kph, a, w)
      w = _wheel(w, a, g, 300)
    peak = w
    for _ in range(300):
      a, g, *_ = sim.step(0., w, 0, kph, kph < 30)
      w = _wheel(w, a, g, 0)
      assert w <= peak + 1.0, (kph, w, peak)


def test_quick_real_ramp_1222_keeps_force():
  for closed in (False, True):
    res = _replay_ramp_1222(closed, True)[100:]
    assert min(g for _, _, g, _ in res) > 80


# ── 큰 회전 (2027-01-03) ──
def _turn(quick, tgt, tq, kph=15., n=400):
  """깜빡이 켠 회전: 오파 목표가 2초 동안 tgt까지 꺾이고 운전자는 tq로 살짝 거듦. (핸들 각, 넘긴 프레임 수, 최대 명령각)"""
  sim = Sim(quick)
  w, given, top = 0., 0, 0.
  for i in range(n):
    a, g, y, _ = sim.step(tgt * min(i / 200., 1.), w, tq, kph, True)
    w = _wheel(w, a, g, tq)
    given += y
    top = max(top, abs(a))
  return w, given, top


def test_light_hand_does_not_give_up_turn():
  for tgt in (60., 100., -100.):
    s = 1. if tgt > 0 else -1.
    w, given, _ = _turn(True, tgt, 90. * s)
    assert given == 0 and abs(w) > abs(tgt) * 0.9, (tgt, w, given)
  assert _turn(False, 100., 90.)[1] > 100      # 예전: 손힘 90에 다 넘김


def test_turn_beyond_limit_still_hands_over():
  assert _turn(True, 220., 130.)[1] > 100


def test_big_turn_has_more_force():
  cc = Sim(True).cc
  assert cc._max_gain(10., 100., True) > cc._max_gain(10., 100., False) + 50
  assert cc._max_gain(10., 5., True) == cc._max_gain(10., 5., False)   # 작은 각은 그대로 (저속 떨림)


class _EPS:
  """한계 시험용: 조향 모터 상태까지 흉내."""
  def __init__(self, test=True):
    CP = CarInterface.get_non_essential_params(CAR.KIA_PV5)
    self.cc, self.test = CarController(DBC[CP.carFingerprint], CP), test

  def step(self, tgt, wheel, kph, fault=0, active=True, lat=True, blink=True):
    CC = structs.CarControl()
    CC.latActive = CC.enabled = lat
    CC.actuators.steeringAngleDeg = tgt
    CC.cruiseControl.junpilotQuickYield = True
    CC.cruiseControl.junpilotBigTurnTest = self.test
    out = structs.CarState()
    out.steeringAngleDeg, out.vEgoRaw, out.vEgo, out.leftBlinker = wheel, kph / 3.6, kph / 3.6, blink
    try:
      self.cc.update(CC, NS(out=out, lfa_alt=None, pv5_aci_fault=fault, pv5_aci_active=active), 0)
    except Exception:
      pass
    return self.cc.apply_angle_last


def test_angle_limit_test_mode():
  for test, kph, top in ((False, 10., 119.9), (True, 10., 139.9), (True, 28., 119.9)):
    e, a = _EPS(test), 0.
    for _ in range(600):
      a = e.step(200., a, kph)
    assert abs(a - top) < 0.05 or (kph > 25. and a <= 119.9), (test, kph, a)


def test_angle_limit_backs_off_on_eps_fault():
  for bad in ({"fault": 4}, {"fault": 1}, {"active": False}):
    e, a = _EPS(), 0.
    for _ in range(600):
      a = e.step(200., a, 10.)
    assert a > 139.
    for _ in range(100):
      last, a = a, e.step(200., a, 10., **bad)
      assert abs(a - last) < 1.3      # 한꺼번에 튀지 않음 (판다가 막지 않게)
    for _ in range(300):
      a = e.step(200., a, 10.)
    assert a <= 119.95 and e.cc.angle_test_off, (bad, a)


def test_angle_limit_inactive_stays_at_stock_range():
  e = _EPS()
  assert e.step(0., 160., 5., lat=False) == 119.9


# ── 골목 쏠림 (2027-01-03 03:40) ──
def test_no_extra_force_without_driver_intent():
  e, a = _EPS(), 0.
  for _ in range(600):
    a = e.step(-200., a, 10., blink=False)
  assert a >= -119.95 and e.cc.angle_gain <= 171.      # 깜빡이도 손힘도 없으면 한계·힘을 높이지 않음


def test_refusing_wrong_path_is_light():
  """오파가 오른쪽 150도를 원할 때 왼쪽으로 300만 밀면 거의 다 비켜 줌."""
  sim = Sim(True)
  w = _settle(sim, -25., 9.)
  for _ in range(150):
    a, g, *_ = sim.step(-150., w, 300., 9.)
    w = _wheel(w, a, g, 300.)
  assert (sim.cc.share > 0.9 or sim.cc.turn_yield) and w > -25. and g <= 85., (sim.cc.share, w, g)
