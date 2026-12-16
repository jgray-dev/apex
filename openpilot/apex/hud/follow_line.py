"""Apex 3D road-projected follow-distance guide bar (ported from FunnyPilot 3.7.1).

Draws a minimal neutral-white bar across the curved model path at the planner's held
follow distance (/dev/shm/apex_follow). Tints toward red ONLY when a lead sits inside
the desired gap (reaching full red at half the desired gap).
"""
from __future__ import annotations

import math
import time

import numpy as np
import raylib_nb as rl

from openpilot.apex.brake_light_shm import FollowSnapshot, read_follow_state

HALF_WIDTH_M = 1.45
GAP_TAU = 0.30
EASE_TAU = 0.18
MAX_GAP_M = 120.0
_READ_PERIOD_S = 0.05
_STROKES = ((2.2, 0.12), (1.0, 0.48))
TINT_FULL_FRAC = 0.5

GUIDE_RGB = (245, 248, 250)
HALT_RGB = (0xFF, 0x5A, 0x52)


def _clamp(x: float, lo: float, hi: float) -> float:
  return lo if x < lo else hi if x > hi else x


class _Eased:
  def __init__(self, initial: float = 0.0, tau: float = EASE_TAU):
    self.x = float(initial)
    self.tau = float(tau)
    self._t: float | None = None

  def update(self, target: float) -> float:
    now = time.monotonic()
    dt = 0.0 if self._t is None else min(max(now - self._t, 0.0), 0.25)
    self._t = now
    if dt <= 0.0 or self.tau <= 0.0:
      self.x = target
    else:
      k = 1.0 - math.exp(-dt / self.tau)
      self.x += (target - self.x) * k
    return self.x


def follow_line_segment(path_pts: np.ndarray, gap_m: float, half_width: float = HALF_WIDTH_M):
  """Two 3-D points (left, right) across the model path at gap_m metres."""
  try:
    pts = np.asarray(path_pts, dtype=np.float64)
    g = float(gap_m)
  except (TypeError, ValueError):
    return None
  if pts.ndim != 2 or pts.shape[1] != 3 or pts.shape[0] < 2:
    return None
  if not math.isfinite(g) or g <= 0.0 or not math.isfinite(half_width) or half_width <= 0.0:
    return None
  xs = pts[:, 0]
  if not np.all(np.isfinite(pts)) or g > xs[-1] or g < xs[0]:
    return None

  i = int(np.searchsorted(xs, g, side="right")) - 1
  i = max(0, min(i, pts.shape[0] - 2))
  p0, p1 = pts[i], pts[i + 1]
  span = p1[0] - p0[0]
  f = 0.0 if span <= 1e-9 else _clamp((g - p0[0]) / span, 0.0, 1.0)
  centre = p0 + f * (p1 - p0)

  tx, ty = float(p1[0] - p0[0]), float(p1[1] - p0[1])
  n = math.hypot(tx, ty)
  nx, ny = (0.0, 1.0) if n < 1e-9 else (-ty / n, tx / n)
  offset = np.array([nx * half_width, ny * half_width, 0.0])
  return centre + offset, centre - offset


def tint_for(gap_m: float, lead: bool, d_rel_m: float) -> float:
  """0 (white) .. 1 (red) as lead closes inside the desired gap."""
  try:
    g, d = float(gap_m), float(d_rel_m)
  except (TypeError, ValueError):
    return 0.0
  if not lead or not (math.isfinite(g) and math.isfinite(d)) or g <= 0.0:
    return 0.0
  span = g * TINT_FULL_FRAC
  return _clamp((g - d) / span, 0.0, 1.0) if span > 0.0 else 0.0


def _project(transform: np.ndarray, p):
  v = transform @ np.array([p[0], p[1], p[2]], dtype=np.float64)
  if abs(v[2]) < 1e-6 or v[2] < 0.0:
    return None
  return float(v[0] / v[2]), float(v[1] / v[2])


class FollowLine:
  def __init__(self):
    self._alpha = _Eased(0.0)
    self._gap = _Eased(0.0, tau=GAP_TAU)
    self._tint = _Eased(0.0)
    self._cache = FollowSnapshot()
    self._cache_t = 0.0

  def _read(self) -> FollowSnapshot:
    now = time.monotonic()
    if now - self._cache_t >= _READ_PERIOD_S:
      self._cache = read_follow_state()
      self._cache_t = now
    return self._cache

  def draw(self, model_renderer, sm, rect) -> None:
    try:
      long_active = bool(sm["carControl"].longActive)
    except Exception:
      long_active = False

    snap = self._read()
    show = long_active and snap.valid and 0.0 < snap.desired_dist <= MAX_GAP_M
    alpha = self._alpha.update(1.0 if show else 0.0)
    gap = self._gap.update(snap.desired_dist if show else self._gap.x)

    lead, d_rel = False, 0.0
    try:
      l1 = sm["radarState"].leadOne
      lead, d_rel = bool(l1.present), float(l1.dRel)
    except Exception:
      lead, d_rel = snap.has_lead, snap.lead_dist
    tint = self._tint.update(tint_for(gap, lead, d_rel) if show else 0.0)
    if alpha < 0.02:
      return

    try:
      path = getattr(model_renderer, "_path", None)
      pts = getattr(path, "raw_points", None)
      transform = getattr(model_renderer, "_car_space_transform", None)
      if pts is None or transform is None or len(pts) < 2:
        return
      z_off = float(getattr(model_renderer, "_path_offset_z", 0.0))

      seg = follow_line_segment(pts, gap)
      if seg is None:
        return
      left = seg[0] + np.array([0.0, 0.0, z_off])
      right = seg[1] + np.array([0.0, 0.0, z_off])

      L = _project(transform, left)
      R = _project(transform, right)
      if L is None or R is None:
        return
      for x, y in (L, R):
        if not (rect.x <= x <= rect.x + rect.width and rect.y <= y <= rect.y + rect.height):
          return

      span_px = math.hypot(R[0] - L[0], R[1] - L[1])
      base = min(max(span_px * 0.022, 1.5), 9.0)
      r = int(GUIDE_RGB[0] + (HALT_RGB[0] - GUIDE_RGB[0]) * tint)
      g = int(GUIDE_RGB[1] + (HALT_RGB[1] - GUIDE_RGB[1]) * tint)
      b = int(GUIDE_RGB[2] + (HALT_RGB[2] - GUIDE_RGB[2]) * tint)
      lv, rv = rl.Vector2(L[0], L[1]), rl.Vector2(R[0], R[1])
      for mult, a in _STROKES:
        col = rl.Color(r, g, b, int(_clamp(a * alpha, 0.0, 1.0) * 255))
        rl.draw_line_ex(lv, rv, base * mult, col)
    except Exception:
      pass
