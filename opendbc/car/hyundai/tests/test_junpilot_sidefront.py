import math

from opendbc.car.hyundai.junpilot_sidefront import SideFront, in_way

V = 57 / 3.6
DT = 0.05


def trk(d, y, v_kph, cnt=20, v_ego=V):
  return {"VALID_CNT": cnt, "LONG_DIST": d, "LAT_DIST": y, "LAT_SPEED": 0.0, "REL_SPEED": v_kph / 3.6 - v_ego}


def run(s, secs, tracks=(), l=False, r=False, spot_l=False, spot_r=False):
  for _ in range(round(secs / DT)):
    out = s.update(DT, list(tracks), V, 0.0, l, r, spot_l, spot_r)
  return out


def test_in_way():
  assert in_way(trk(3.8, -2.8, 61), V, 0.0, False)          # 12/23 09:42:43 오른쪽 앞 차
  assert not in_way(trk(3.8, -2.8, 61), V, 0.0, True)       # 왼쪽으로 갈 때는 상관없음
  assert in_way(trk(3.8, 2.8, 61), V, 0.0, True)
  assert not in_way(trk(20, -2.8, 61), V, 0.0, False)       # 충분히 앞
  assert in_way(trk(20, -2.8, 30), V, 0.0, False)           # 같은 거리라도 훨씬 느린 차
  assert not in_way(trk(10, -1.0, 57), V, 0.0, False)       # 우리 차로 앞차
  assert not in_way(trk(10, -5.5, 57), V, 0.0, False)       # 두 차로 옆
  assert not in_way(trk(5, -2.7, 1), V, 0.0, False)         # 가드레일
  assert not in_way(trk(2, -2.8, 13), V, 0.0, False)        # 가까운 가드레일은 13km/h로 잡히기도 함
  assert not in_way(trk(3.8, -2.8, 61, cnt=2), V, 0.0, False)
  assert not in_way(trk(float("nan"), -2.8, 61), V, 0.0, False)


def test_curve():
  # 왼쪽 커브(반경 300m) 20m 앞에서 경로는 왼쪽으로 0.67m
  c = 1 / 300
  assert in_way(trk(20, 1.9 + 0.67, 30), V, c, True)
  assert not in_way(trk(20, 1.3 + 0.67, 30), V, c, True)    # 경로 기준으로는 우리 차로
  assert not in_way(trk(40, 3.0, 20), V, 1 / 100, True)     # 많이 휘면 판단하지 않음


def test_gap_between_spot_and_radar():
  # 09:42:43 순서: 감지 꺼짐 → 0.5초 뒤 레이더에 3.8m 앞 차 → 계속 막혀 있어야 함
  s = SideFront()
  assert run(s, 1.0, r=True, spot_r=True) == (False, True)
  for _ in range(10):
    assert s.update(DT, [], V, 0.0, False, True, False, False) == (False, True)
  for _ in range(60):
    assert s.update(DT, [trk(3.8, -2.8, 58)], V, 0.0, False, True, False, False) == (False, True)
  assert run(s, 0.3, r=True) == (False, True)   # 레이더가 잠깐 놓쳐도 유지
  assert run(s, 0.4, r=True) == (False, False)


def test_spot_hold_ends():
  s = SideFront()
  run(s, 0.5, l=True, spot_l=True)
  assert run(s, 0.9, l=True) == (True, False)
  assert run(s, 0.2, l=True) == (False, False)


def test_only_with_blinker_and_that_side():
  s = SideFront()
  t = [trk(3.8, -2.8, 58)]
  assert run(s, 1.0, t, spot_r=True) == (False, False)
  assert run(s, 1.0, t, l=True) == (False, False)
  assert run(s, 1.0, t, l=True, r=True) == (False, False)   # 비상등
  assert run(s, 1.0, t, r=True) == (False, True)


def test_single_blip_ignored():
  s = SideFront()
  run(s, 0.5, r=True)
  assert s.update(DT, [trk(3.8, -2.8, 58)], V, 0.0, False, True, False, False) == (False, False)
  assert s.update(DT, [], V, 0.0, False, True, False, False) == (False, False)
  assert math.isclose(s.on_t, 0.0)
