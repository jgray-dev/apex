"""Automatic lane changes: the blinker alone starts one after a short wait, if there is a lane there and its blind spot is clear.

Works like sunnypilot's 0.5 s timer with its blind spot delay, from `lane_change_min_mph` (45) up. It only decides when
openpilot's own lane change starts (selfdrive/controls/lib/desire_helper.py), nudging the wheel still starts one too
(lane or not: the driver can see). One per blinker use.

"Only if there is a lane" (Apex 1.1.11, the idea from StarPilot's lane detection): the driving model always draws the
far lane line about 3 m out, even where there is no lane, so its width alone says nothing (user's K5, routes 21-2e: a
"3 m lane" to the left on 100% of the highway frames, really there on about half). What tells them apart is how far the
road edge is beyond our lane line (a lane plus its shoulder, vs. a 1-3 m shoulder) and how sure the model is of the
far line. Replayed over routes 21-2e: 73 of the 74 logged lane changes had a lane by this test (the other was into an
exit with no far line and 3 m to the edge), and 40% / 94% of highway frames showed one left / right.
"""
from __future__ import annotations

import time
from collections import deque

from openpilot.common.realtime import DT_MDL

BLINKER_WAIT = 0.5     # s from blinker to lane change
BLINDSPOT_WAIT = 1.0   # s the blind spot has to stay clear after a car was in it
MIN_SPEED_MPH = 45.0   # default for `lane_change_min_mph`: the blinker means a turn below it (steering pauses)
MPH_TO_MS = 0.44704

LANE_LOOK_M = 40.0       # judge the lane over the next 40 m
LANE_MIN_WIDTH = 2.7     # m between our line and the far line / road edge
LANE_LINE_PROB = 0.3     # how sure the model must be of the far line ...
LANE_EDGE_CLEAR = 4.5    # ... unless the road edge is this far past our line (a shoulder alone is ~3 m)
LANE_FRAMES = 10         # judged over the last 0.5 s of model frames
LANE_FRAMES_OK = 8       # of which this many must show the lane


def has_blindspot_monitor(CP) -> bool:
  """Without the sensors the blind spot always reads clear, so there must be no automatic lane changes."""
  if CP.brand != "hyundai":
    return False
  from opendbc.car.hyundai.values import HyundaiFlags
  return bool(CP.flags & HyundaiFlags.HAS_BSM)


def _mean_gap(line, other, max_x: float) -> float:
  """Mean lateral distance (m) from `line` to `other` over the next max_x metres of `line`."""
  xs, ys = list(line.x), list(line.y)
  ox, oy = list(other.x), list(other.y)
  if len(xs) < 2 or len(xs) != len(ys) or len(ox) < 2 or len(ox) != len(oy):
    raise ValueError("no line")
  total, n = 0.0, 0
  j = 0
  for x, y in zip(xs, ys, strict=True):
    if x < 0.0 or x > max_x:
      continue
    while j < len(ox) - 2 and ox[j + 1] < x:
      j += 1
    span = ox[j + 1] - ox[j]
    f = 0.0 if span <= 0 else min(1.0, max(0.0, (x - ox[j]) / span))
    total += abs(y - (oy[j] * (1.0 - f) + oy[j + 1] * f))
    n += 1
  if n < 2:
    raise ValueError("short line")
  return total / n


def lane_there(model, left: bool) -> bool:
  """One model frame: is there a lane beside ours on that side?"""
  lines, probs, edges = model.laneLines, list(model.laneLineProbs), model.roadEdges
  if len(lines) != 4 or len(probs) != 4 or len(edges) != 2:
    return False
  ours, far, edge = (lines[1], lines[0], edges[0]) if left else (lines[2], lines[3], edges[1])
  far_prob = probs[0] if left else probs[3]
  try:
    to_far = _mean_gap(ours, far, LANE_LOOK_M)
    to_edge = _mean_gap(ours, edge, LANE_LOOK_M)
  except ValueError:
    return False
  if to_edge >= LANE_EDGE_CLEAR:
    return True
  return far_prob >= LANE_LINE_PROB and to_far >= LANE_MIN_WIDTH and to_edge >= LANE_MIN_WIDTH


class LaneWatch:
  """Whether there has been a lane on each side over the last 0.5 s (one look per model frame)."""

  def __init__(self):
    self._left: deque[bool] = deque(maxlen=LANE_FRAMES)
    self._right: deque[bool] = deque(maxlen=LANE_FRAMES)

  def reset(self) -> None:
    self._left.clear()
    self._right.clear()

  def update(self, model) -> None:
    self._left.append(lane_there(model, True))
    self._right.append(lane_there(model, False))

  def available(self, left: bool) -> bool:
    seen = self._left if left else self._right
    return len(seen) >= LANE_FRAMES_OK and sum(seen) >= LANE_FRAMES_OK


class AutoLaneChange:
  def __init__(self, available: bool = False):
    self.available = available
    self.allowed = False
    self.wait = BLINKER_WAIT
    self.direction = None
    self.lanes = LaneWatch()
    self.min_speed = MIN_SPEED_MPH * MPH_TO_MS
    self._cfg_t = -1e9

  def refresh_config(self) -> None:
    now = time.monotonic()
    if now - self._cfg_t < 5.0:
      return
    self._cfg_t = now
    from openpilot.apex import load_config
    self.min_speed = float(load_config().get("lane_change_min_mph", MIN_SPEED_MPH)) * MPH_TO_MS

  def observe(self, model) -> None:
    """Every model frame: keeps the lane check current. No model (or a broken one): no lanes, so only a nudge."""
    self.refresh_config()
    if model is None:
      self.lanes.reset()
    else:
      self.lanes.update(model)

  def start(self, direction, fresh_blinker: bool) -> None:
    """fresh_blinker: it came on while steering was already active. Turning steering on with the blinker on is no request."""
    self.allowed = self.available and fresh_blinker
    self.wait = BLINKER_WAIT
    self.direction = direction

  def stop(self) -> None:
    """Done with this blinker: another change takes a nudge, or the blinker again."""
    self.allowed = False

  def update(self, direction, blindspot: bool, brake_pressed: bool, steering_against: bool, v_ego: float, left: bool) -> bool:
    """Called every model frame while waiting to change lanes. True when it should start.

    left: the side asked for. No lane there, or too slow: it just waits, so a lane that opens up (or speeding up)
    still starts it while the blinker is on.
    """
    if direction != self.direction:  # straight from one side to the other
      self.start(direction, True)
    if brake_pressed:
      self.allowed = False
    clear = v_ego >= self.min_speed and self.lanes.available(left)
    if blindspot:
      self.wait = BLINDSPOT_WAIT
    elif steering_against or not clear:
      self.wait = max(self.wait, BLINKER_WAIT)
    else:
      self.wait -= DT_MDL
    return self.allowed and clear and not blindspot and not steering_against and self.wait < DT_MDL / 2
