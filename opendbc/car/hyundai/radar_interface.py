import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.values import DBC, CAR
from opendbc.car.hyundai.hyundaicanfd import CanBus

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32

# 준파일럿: PV5 (CAN-FD) 전방 레이더 트랙. carrot/hkg 분석값 (opendbc dbc/generator/hyundai/hyundai_canfd_radar.dbc)
PV5_RADAR_START = 0x3A5
PV5_RADAR_COUNT = 32

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.pv5 = CP.carFingerprint == CAR.KIA_PV5
    if self.pv5:
      msgs = [(f"RADAR_TRACK_{a:x}", 20) for a in range(PV5_RADAR_START, PV5_RADAR_START + PV5_RADAR_COUNT)]
      self.rcp = None if CP.radarUnavailable else CANParser("hyundai_canfd_radar_generated", msgs, CanBus(CP).ACAN)
      self.trigger_msg = PV5_RADAR_START + PV5_RADAR_COUNT - 1
      return
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1

  def _update_pv5(self, rcp):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True
    for addr in range(PV5_RADAR_START, PV5_RADAR_START + PV5_RADAR_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]
      if msg["VALID_CNT"] <= 10 or not (0.5 < msg["LONG_DIST"] < 200.0):
        self.pts.pop(addr, None)
        continue
      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1
      p = self.pts[addr]
      p.dRel = msg["LONG_DIST"]
      p.yRel = msg["LAT_DIST"]
      p.vRel = msg["REL_SPEED"]
    ret.points = list(self.pts.values())
    return ret

  def _update(self, rcp, updated_messages):
    if self.pv5:
      return self._update_pv5(rcp)
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      valid = msg['STATE'] in (3, 4)
      if valid:
        azimuth = math.radians(msg['AZIMUTH'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
        self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
        self.pts[addr].vRel = msg['REL_SPEED']

      else:
        del self.pts[addr]

    ret.points = list(self.pts.values())
    return ret
