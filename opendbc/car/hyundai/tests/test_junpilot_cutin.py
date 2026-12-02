from opendbc.car.hyundai.junpilot_cutin import CutInDetector, candidate


def trk(d, y, vy, rel=0.0, cnt=20):
  return {"VALID_CNT": cnt, "LONG_DIST": d, "LAT_DIST": y, "LAT_SPEED": vy, "REL_SPEED": rel}


V = 20.0


def test_candidate():
  assert candidate(trk(15, 2.5, -0.8), V) is not None      # 왼쪽 차가 우리 쪽으로
  assert candidate(trk(15, -2.5, 0.8), V) is not None      # 오른쪽 차가 우리 쪽으로
  assert candidate(trk(15, 2.5, 0.8), V) is None           # 멀어지는 중
  assert candidate(trk(15, 2.5, -0.1), V) is None          # 그냥 옆 차선 주행
  assert candidate(trk(15, 0.5, -0.8), V) is None          # 이미 우리 차선 (앞차 처리)
  assert candidate(trk(15, 2.5, -0.8, rel=-V), V) is None  # 서 있는 물체
  assert candidate(trk(15, 2.5, -3.5), V) is None          # 너무 빠른 옆 이동 (교차 차)
  assert candidate(trk(15, 2.5, -0.8, cnt=5), V) is None   # 아직 불확실한 트랙


def test_confirm_and_hold():
  det = CutInDetector()
  t = [trk(15, 2.5, -0.8, rel=-2.0)]
  assert det.update(t, V, 0.1) == (0.0, 0.0)  # 0.1초는 아직
  v, d = det.update(t, V, 0.1)
  assert abs(v - 18.0) < 1e-6 and d == 15
  for _ in range(15):
    assert det.update([], V, 0.1)[0] > 0      # 2초 유지
  for _ in range(10):
    out = det.update([], V, 0.1)
  assert out == (0.0, 0.0)


def test_blinker_pause():
  # 64번 주행 22:07:26: 우리가 오른쪽 깜빡이로 차선 변경 중, 옆 차로 물체가 다가오는 것처럼 보여 최대 제동
  det = CutInDetector()
  t = [trk(15, -2.5, 0.8, rel=-2.0)]
  for _ in range(5):
    assert det.update(t, V, 0.1, blinker=True) == (0.0, 0.0)
  for _ in range(24):  # 끈 뒤 2.5초 동안도 쉼
    assert det.update(t, V, 0.1) == (0.0, 0.0)
  det.update(t, V, 0.1); det.update(t, V, 0.1)
  assert det.update(t, V, 0.1)[0] > 0  # 그 뒤에는 다시 판단


def test_blinker_drops_hold():
  det = CutInDetector()
  t = [trk(15, 2.5, -0.8, rel=-2.0)]
  det.update(t, V, 0.1); det.update(t, V, 0.1)
  assert det.update([], V, 0.1)[0] > 0
  assert det.update([], V, 0.1, blinker=True) == (0.0, 0.0)  # 깜빡이를 켜면 유지 중이던 것도 버림


def test_passing_slow_car():
  # 바로 옆 앞쪽(10m 안) 훨씬 느린 차는 우리가 지나치는 중
  assert candidate(trk(5, -2.5, 1.5, rel=-12.0), V) is None
  assert candidate(trk(5, -2.5, 1.5, rel=-2.0), V) is not None
  assert candidate(trk(20, -2.5, 0.8, rel=-12.0), V) is not None  # 멀면 그대로 판단
