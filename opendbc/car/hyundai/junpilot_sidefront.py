"""준파일럿: 차선을 바꾸려는 쪽 '앞'에 차가 있는지 레이더로 확인해 측후방 감지에 더한다.

12/23 09:42:43: 오른쪽 차가 측후방 감지 범위를 벗어나고 0.4초 뒤 차선 변경을 시작했는데, 그 차는 오른쪽 3.8m 앞에
있었고 곧 브레이크를 밟아 운전자가 직접 멈춤. 측후방 감지는 옆·뒤만 보고, 레이더에는 0.5초쯤 뒤에야 나타난다. 그래서
1) 감지가 꺼진 뒤 1초는 아직 있는 것으로 보고 (감지기와 레이더 사이 빈틈)
2) 옆 차로 앞쪽 가까이에 움직이는 차가 있으면 있는 것으로 본다.

깜빡이를 켠 쪽만 본다. 차선 변경을 시작해도 되는지(와 안내)에만 쓰이고, 시작한 변경을 멈추거나 속도를 바꾸지 않는다.
서 있는 물체는 보지 않는다: 램프·다리의 가드레일이 1.5~3m 옆에 줄지어 있어 멀쩡한 변경까지 막는다 (12/23 09:34:34).
"""
import math

LAT_MIN = 1.5               # m, 가까운 쪽 끝이 이보다 안쪽이면 우리 차로 앞차
LAT_MAX = 4.2               # m, 이보다 바깥은 두 차로 옆
MOVING_MIN = 5.0            # m/s, 가까운 가드레일은 2~4m/s로 잡히기도 함
GAP_MIN, GAP_T = 4.0, 0.5   # 필요한 거리 = 4m + 0.5초
CLOSE_T = 2.5               # s, 우리가 더 빠르면 이 시간 동안 좁혀질 거리를 더함
MAX_DIST = 50.0             # m
OFFSET_MAX = 1.5            # m, 커브에서 경로가 이보다 많이 휘는 거리는 어느 차로인지 불확실해 보지 않음
ON_TIME, OFF_TIME = 0.1, 0.5   # s
SPOT_HOLD = 1.0             # s
VALID_MIN = 5


def in_way(t: dict, v_ego: float, curvature: float, left: bool) -> bool:
  """레이더 트랙 하나가 그쪽 옆 차로로 들어가는 데 방해가 되는지. 가로 위치와 곡률은 왼쪽이 +."""
  if t["VALID_CNT"] <= VALID_MIN:
    return False
  d, y, v_rel = t["LONG_DIST"], t["LAT_DIST"], t["REL_SPEED"]
  if not all(math.isfinite(x) for x in (d, y, v_rel, v_ego, curvature)) or not 0.0 < d < MAX_DIST:
    return False
  if v_ego + v_rel < MOVING_MIN:
    return False
  offset = 0.5 * curvature * d * d
  if abs(offset) > OFFSET_MAX:
    return False
  side = (y - offset) if left else (offset - y)
  return LAT_MIN < side < LAT_MAX and d < GAP_MIN + GAP_T * v_ego + CLOSE_T * max(-v_rel, 0.0)


class SideFront:
  def __init__(self):
    self.left: bool | None = None
    self.on_t = 0.0
    self.off_t = 0.0
    self.front = False
    self.hold = [0.0, 0.0]   # 왼쪽, 오른쪽 감지가 꺼진 뒤 남은 시간

  def update(self, dt: float, tracks: list[dict], v_ego: float, curvature: float,
             blinker_l: bool, blinker_r: bool, spot_l: bool, spot_r: bool) -> tuple[bool, bool]:
    """(왼쪽 막힘, 오른쪽 막힘). 원래 감지에 '또는'으로 더해 쓴다."""
    for i, spot in enumerate((spot_l, spot_r)):
      self.hold[i] = SPOT_HOLD if spot else max(self.hold[i] - dt, 0.0)
    left = blinker_l if blinker_l != blinker_r else None
    if left != self.left:
      self.left, self.on_t, self.off_t, self.front = left, 0.0, 0.0, False
    if left is None:
      return False, False
    if any(in_way(t, v_ego, curvature, left) for t in tracks):
      self.on_t, self.off_t = self.on_t + dt, 0.0
      self.front = self.front or self.on_t >= ON_TIME - 1e-6
    else:
      self.on_t, self.off_t = 0.0, self.off_t + dt
      self.front = self.front and self.off_t < OFF_TIME
    block = self.front or self.hold[0 if left else 1] > 1e-6
    return (block, False) if left else (False, block)
