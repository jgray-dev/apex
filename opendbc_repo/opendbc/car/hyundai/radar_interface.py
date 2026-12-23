import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.values import DBC

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32

# apex: card frames (100 Hz) without a complete radar frame before falling back to camera-only leads.
# The Mando radar sends a frame every 20-50 ms. A radar that goes quiet sends no frame, so no error
# either: without this, radarTracks just stopped, radard marked radarState invalid, and plannerd's
# outputs followed ("Communication Issue Between Processes: longitudinalPlan, radarState, driverAssistance").
# While quiet, publish empty radar data at 20 Hz: exactly what a K5 without radar points always does.
RADAR_QUIET_FRAMES = 20
# apex: a summary of what the radar sent, in the swaglog, so a drive can be checked without reading the rlog.
# The first after 5 s, then every 60 s (card calls update at 100 Hz).
RADAR_LOG_FIRST = 500
RADAR_LOG_EVERY = 6000
# apex: a radar frame with bus errors (late or missing track messages) used to raise canError, and with openpilot
# longitudinal selfdrived turns that into "CAN Error" and disengages. Stock never reads this bus on the K5, so
# such a frame is camera-only instead: no points, no error. The car's own CAN (carState.canValid) is untouched.

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1
    self.quiet_frames = 0
    self.quiet = False
    self.bad_frames = 0
    self.calls = 0
    self.next_log = RADAR_LOG_FIRST
    self._reset_stats()

  def _reset_stats(self):
    self.stat_frames = 0       # complete radar frames
    self.stat_with_points = 0  # ... of which had at least one tracked point
    self.stat_max_points = 0
    self.stat_bad = 0          # ... of which had bus errors
    self.stat_states = [0] * 8  # track STATE values seen (3 and 4 are points)

  def _log_stats(self):
    self.calls += 1
    if self.calls < self.next_log:
      return
    self.next_log += RADAR_LOG_EVERY
    states = {i: n for i, n in enumerate(self.stat_states) if n}
    carlog.warning(f"apex radar: {self.stat_frames} frames, {self.stat_with_points} with points, max {self.stat_max_points}, "
                   f"bad {self.stat_bad}, quiet {self.quiet}, track states {states}")
    self._reset_stats()

  def update(self, can_strings):
    ret = super().update(can_strings)
    if self.rcp is None:
      return ret
    self._log_stats()
    if ret is not None:
      if self.quiet:
        carlog.warning(f"apex radar: points back after {self.quiet_frames} frames")
      self.quiet = False
      self.quiet_frames = 0
      self.stat_frames += 1
      self.stat_with_points += len(ret.points) > 0
      self.stat_max_points = max(self.stat_max_points, len(ret.points))
      self.stat_bad += bool(ret.errors.canError)
      if ret.errors.canError:
        if self.bad_frames == 0:
          carlog.error("apex radar: radar bus errors, using camera-only leads")
        self.bad_frames += 1
        return structs.RadarData()
      if self.bad_frames:
        carlog.warning(f"apex radar: radar bus good again after {self.bad_frames} bad frames")
        self.bad_frames = 0
      return ret

    self.quiet_frames += 1
    if self.quiet_frames < RADAR_QUIET_FRAMES:
      return None
    if not self.quiet:
      carlog.error("apex radar: no radar frame for 0.2 s, using camera-only leads")
      self.quiet = True
      self.pts.clear()
      self.updated_messages.clear()
    if (self.quiet_frames - RADAR_QUIET_FRAMES) % 5 == 0:
      return structs.RadarData()
    return None

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      self.stat_states[int(msg['STATE']) & 7] += 1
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
