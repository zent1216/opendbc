"""준파일럿: 전방 레이더 트랙으로 옆 차선 차의 끼어들기를 미리 감지 (OPKR 끼어들기 감속 참고).

세 경우를 '끼어들기'로 본다.
1) 옆 차선(가로 1.2~3.3m)에서 움직이는 차가 우리 차선 쪽으로 옆걸음질(0.3m/s 이상)하고
   1.5초 안에 차선 경계(1.3m)에 닿을 것 같을 때
2) 차선을 물고 있는 차: 가로 1.0~1.7m(레이더는 차의 가까운 쪽 끝을 줌, 보통 옆 차선 차는 2.0m 이상)에
   멈춰 있지 않은 차가 0.5초 넘게 있을 때. 커브에서는 판단하지 않는다.
같은 차를 0.2초 이상 연속으로 볼 때만 인정하고, 한 번 인정하면 2초 동안 유지한다.
결과: 끼어드는 차의 속도(m/s)와 거리(m). 없으면 0.
"""
RADAR_MSG = "RADAR_TRACK_{:x}"
RADAR_ADDRS = range(0x3A5, 0x3C5)

LANE_EDGE = 1.3       # m, 우리 차선 중심에서 경계까지 (이보다 안쪽은 이미 들어온 차: 앞차 처리에 맡김)
SIDE_MAX = 3.3        # m, 옆 차선 바깥 끝
LAT_SPEED_MIN = 0.3   # m/s, 우리 쪽으로 다가오는 옆 속도
LAT_SPEED_MAX = 2.5   # m/s, 이보다 빠르면 교차로 횡단 차 등 (차선 변경이 아님)
ENTER_TIME = 1.5      # s, 이 시간 안에 경계에 닿을 것 같으면
MIN_DIST, MAX_DIST = 2.0, 45.0
MOVING_MIN = 3.0      # m/s, 서 있는 물체(주차 차, 가드레일) 제외
CONFIRM_TIME = 0.2
HOLD_TIME = 2.0
# 우리가 깜빡이를 켜고 차선을 바꾸는 동안과 끈 뒤 잠깐은 판단하지 않음:
# 우리가 옆으로 움직이면 옆 차로 물체가 우리 쪽으로 다가오는 것처럼 보임
# (64번 주행 22:07:26 - 오른쪽 차로 2.3m 앞 15km/h 물체를 끼어들기로 보고 최대 제동)
BLINKER_PAUSE = 2.5
PASSING_NEAR = 10.0   # m, 이보다 가깝고
PASSING_SPEED = 5.0   # m/s, 우리보다 이만큼 이상 느린 차는 우리가 지나치는 중 (앞으로 못 들어옴)


STRADDLE_MIN, STRADDLE_MAX = 1.0, 1.7   # m, 차선을 문 차의 가까운 쪽 끝 위치
STRADDLE_DIST = 35.0
STRADDLE_TIME = 0.5
CURVE_OFFSET_MAX = 0.3                  # m, 그 거리에서 경로가 이만큼 휘면 차선 물기 판단 안 함


def straddling(t: dict, v_ego: float, curvature: float) -> tuple[float, float, float] | None:
  """차선을 물고 있는 차면 (속도, 거리)."""
  if t["VALID_CNT"] <= 10:
    return None
  d = t["LONG_DIST"]
  v_lead = v_ego + t["REL_SPEED"]
  if not (MIN_DIST < d < STRADDLE_DIST) or v_lead < MOVING_MIN:
    return None
  # 커브에서는 옆 차선 차도 우리 앞쪽으로 보이므로 판단하지 않음 (레이더 가로 방향 부호가 확실치 않아 보정 대신 건너뜀)
  if abs(0.5 * curvature * d * d) > CURVE_OFFSET_MAX:
    return None
  y = t["LAT_DIST"]
  if not (STRADDLE_MIN < abs(y) < STRADDLE_MAX):
    return None
  toward = -t["LAT_SPEED"] if y > 0 else t["LAT_SPEED"]
  if toward < -LAT_SPEED_MIN:  # 빠져나가는 중
    return None
  return v_lead, d, t["LAT_DIST"]


def candidate(t: dict, v_ego: float) -> tuple[float, float, float] | None:
  """레이더 트랙 하나가 끼어드는 차면 (속도, 거리)를 돌려준다."""
  if t["VALID_CNT"] <= 10:
    return None
  d, vy = t["LONG_DIST"], t["LAT_SPEED"]
  y = t["LAT_DIST"]
  v_lead = v_ego + t["REL_SPEED"]
  if not (MIN_DIST < d < max(MAX_DIST, v_ego * 2.5)) or v_lead < MOVING_MIN:
    return None
  if d < PASSING_NEAR and v_lead < v_ego - PASSING_SPEED:
    return None
  ay = abs(y)
  if not (LANE_EDGE - 0.1 < ay < SIDE_MAX) or abs(vy) > LAT_SPEED_MAX:
    return None
  toward = -vy if y > 0 else vy  # 우리 차선 쪽으로 다가오는 속도
  if toward < LAT_SPEED_MIN or (ay - LANE_EDGE) / toward > ENTER_TIME:
    return None
  return v_lead, d, y


# 3) 바로 옆(앞으로 15m 안) 차가 붙어 들어올 때: 레이더가 주는 옆 속도는 가까운 거리에서 잘 안 맞아서
#    같은 트랙의 가로 위치 변화를 직접 따라가 계산한다 (48번 주행: 4m 옆 차가 0.4m/s로 들어올 때 못 잡던 경우)
NEAR_MAX_DIST = 15.0
NEAR_SIDE_MAX = 2.3        # m, 이보다 바깥은 옆 차선 안쪽에 그대로 있는 차 (보통 2.0~3.0)
NEAR_TOWARD_MIN = 0.3      # m/s, 가로 위치로 계산한 우리 쪽 다가오는 속도
NEAR_ENTER_TIME = 2.5      # s
NEAR_MOVING_MIN = 1.5      # m/s, 막히는 길 저속 끼어들기도 포함
NEAR_PASSING = 2.0         # m/s, 우리가 이보다 빨리 지나치는 차는 앞으로 못 들어옴
VY_TAU = 0.4               # s, 가로 속도 평활


def near_candidate(t: dict, v_ego: float, vy_hist: float) -> tuple[float, float, float] | None:
  if t["VALID_CNT"] <= 5:
    return None
  d, y = t["LONG_DIST"], t["LAT_DIST"]
  v_lead = v_ego + t["REL_SPEED"]
  if not (1.0 < d < NEAR_MAX_DIST) or v_lead < NEAR_MOVING_MIN or v_lead < v_ego - NEAR_PASSING:
    return None
  ay = abs(y)
  if not (LANE_EDGE - 0.1 < ay < NEAR_SIDE_MAX):
    return None
  toward = -vy_hist if y > 0 else vy_hist
  if toward < NEAR_TOWARD_MIN or (ay - LANE_EDGE) / toward > NEAR_ENTER_TIME:
    return None
  return v_lead, d, y


class CutInDetector:
  def __init__(self):
    self.prev: dict[int, tuple[float, float]] = {}  # 트랙 번호 → (거리, 가로)
    self.vy: dict[int, float] = {}                   # 트랙 번호 → 가로 위치로 계산한 옆 속도
    self.seen_t = 0.0      # 연속으로 본 시간
    self.straddle_t = 0.0
    self.hold_t = 0.0      # 남은 유지 시간
    self.v = 0.0
    self.d = 0.0
    self.y = 0.0  # 가로 위치 (화면 표시용)
    self.blinker_t = 0.0  # 깜빡이를 끈 뒤 남은 쉬는 시간

  def update(self, tracks: list[dict], v_ego: float, dt: float, curvature: float = 0.0,
             blinker: bool = False) -> tuple[float, float]:
    if blinker:
      self.blinker_t = BLINKER_PAUSE
    elif self.blinker_t > 0:
      self.blinker_t = max(self.blinker_t - dt, 0.0)
    if self.blinker_t > 0:
      # 우리 차선 변경 중: 판단·유지 모두 멈춤 (트랙 기록도 버려서 끝난 뒤 옆걸음 계산이 튀지 않게)
      self.prev.clear(); self.vy.clear()
      self.seen_t = self.straddle_t = self.hold_t = 0.0
      return 0.0, 0.0
    found = [c for t in tracks if (c := candidate(t, v_ego)) is not None]
    # 트랙별 가로 속도 (같은 물체로 보이면 이어서, 아니면 새로 시작)
    k = min(dt / VY_TAU, 1.0)
    for i, t in enumerate(tracks):
      if t["VALID_CNT"] <= 0:
        self.prev.pop(i, None)
        self.vy.pop(i, None)
        continue
      d, y = t["LONG_DIST"], t["LAT_DIST"]
      p = self.prev.get(i)
      if p is not None and abs(d - p[0]) < 1.5 and abs(y - p[1]) < 0.5 and dt > 0:
        self.vy[i] = self.vy.get(i, 0.0) + k * ((y - p[1]) / dt - self.vy.get(i, 0.0))
      else:
        self.vy[i] = 0.0
      self.prev[i] = (d, y)
      if (c := near_candidate(t, v_ego, self.vy[i])) is not None:
        found.append(c)
    side = [c for t in tracks if (c := straddling(t, v_ego, curvature)) is not None]
    self.straddle_t = self.straddle_t + dt if side else 0.0
    if self.straddle_t >= STRADDLE_TIME:
      found += side
    if found:
      self.seen_t += dt
      if self.seen_t >= CONFIRM_TIME:
        v, d, y = min(found, key=lambda c: c[1])  # 가장 가까운 차
        self.v, self.d, self.y, self.hold_t = v, d, y, HOLD_TIME
    else:
      self.seen_t = 0.0
    if self.hold_t > 0:
      self.hold_t -= dt
      return self.v, self.d
    return 0.0, 0.0
