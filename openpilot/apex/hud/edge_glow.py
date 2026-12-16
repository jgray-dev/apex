"""Apex Edge Glow + Blinker/BSD Side Glows (ported from FunnyPilot 3.7 / Perihelion).

Uses Openpilot 1.0's `raylib_nb as rl` and renders:
  - Dark edge vignette (keeps glow legible against bright sky)
  - Inward-fading status glow (breathes during driver override; reflects MADS lateral-only,
    full engaged, longitudinal-only, override, and disengaged colors)
  - Blinker side pulse (1.5 Hz raised-cosine amber) & Blind-Spot sliding red band (pulses
    red if both blinker and blind spot are active).
"""
from __future__ import annotations

import math

import raylib_nb as rl

ENABLED = True

GLOW_DEPTH = 120
GLOW_ALPHA = 0.60
VIG_DEPTH = 220
VIG_ALPHA = 0.72
STEP_PX = 8

SIDE_DEPTH = 150
SIDE_SLICES = 22
BLINK_HZ = 1.5
BLINK_MIN_A = 0.18
BLINK_MAX_A = 0.85
BSD_ALPHA = 0.92
BSD_CENTRE = 0.72
BSD_EXTENT = 0.34
SLIDE_RATE = 4.5
SLIDE_FROM = 0.65
ALPHA_TAU = 0.08

ATTENTION = (0xFF, 0xB4, 0x54)
HALT = (0xFF, 0x5A, 0x52)

# State palette (RGB)
COLOR_FULL = (0x16, 0x9F, 0x52)       # green: lat + long engaged
COLOR_MADS_LAT = (0x1D, 0x9B, 0xC6)   # cyan-blue: MADS lateral-only
COLOR_LONG_ONLY = (0x2D, 0xB8, 0x7A)  # mint: longitudinal-only
COLOR_OVERRIDE = (0x89, 0x92, 0x8D)   # gray: driver override
COLOR_DISENGAGED = (0x12, 0x28, 0x39) # deep blue: disengaged

KIND_NONE, KIND_BLINKER, KIND_BSD = 0, 1, 2

_cache: dict = {}
_CACHE_MAX = 128


def _clamp(x: float, lo: float, hi: float) -> float:
  return lo if x < lo else hi if x > hi else x


def _rings(rect, depth: int, rgb: tuple[int, int, int], alpha0: float):
  a_bucket = int(_clamp(alpha0, 0.0, 1.0) * 64) * 4
  key = (int(rect.x), int(rect.y), int(rect.width), int(rect.height), depth, rgb, a_bucket)
  hit = _cache.get(key)
  if hit is not None:
    return hit
  d = int(min(depth, max(1, int(rect.width) // 2), max(1, int(rect.height) // 2)))
  out = []
  for i in range(max(1, d // STEP_PX)):
    inset = i * STEP_PX
    a = int(_clamp(alpha0, 0.0, 1.0) * max(0.0, 1.0 - (inset + STEP_PX * 0.5) / d) * 255)
    w, h = rect.width - inset * 2, rect.height - inset * 2
    if w <= 0 or h <= 0:
      break
    if a > 0:
      out.append((rl.Rectangle(rect.x + inset, rect.y + inset, w, h), rl.Color(rgb[0], rgb[1], rgb[2], a)))
  if len(_cache) >= _CACHE_MAX:
    _cache.clear()
  _cache[key] = out
  return out


def _edges(rect, depth: int, rgb: tuple[int, int, int], alpha0: float) -> None:
  for ring, col in _rings(rect, depth, rgb, alpha0):
    rl.draw_rectangle_lines_ex(ring, STEP_PX, col)


def blink_alpha(phase: float) -> float:
  t = 0.5 - 0.5 * math.cos(2.0 * math.pi * phase)
  return BLINK_MIN_A + (BLINK_MAX_A - BLINK_MIN_A) * t


class SideSignal:
  def __init__(self):
    self.kind, self.alpha, self.centre, self.extent = KIND_NONE, 0.0, BSD_CENTRE, BSD_EXTENT
    self._phase, self._slide, self._presence = 0.0, SLIDE_FROM, 0.0

  def update(self, dt: float, blinker: bool, blindspot: bool) -> None:
    dt = min(dt, 0.25) if math.isfinite(dt) and dt > 0.0 else 0.0
    self._phase = (self._phase + dt * BLINK_HZ) % 1.0 if blinker else 0.0
    if blindspot:
      self.kind = KIND_BSD
      wave, target = (blink_alpha(self._phase) if blinker else BSD_ALPHA), 1.0
    elif blinker:
      self.kind = KIND_BLINKER
      wave, target = blink_alpha(self._phase), 1.0
    else:
      wave, target = 0.0, 0.0
    want = 0.0 if blindspot else SLIDE_FROM
    step = SLIDE_RATE * dt
    self._slide = min(want, self._slide + step) if self._slide < want else max(want, self._slide - step)
    k = 1.0 - math.exp(-dt / ALPHA_TAU) if dt > 0.0 else 1.0
    self._presence += (target - self._presence) * k
    if abs(self._presence - target) < 0.004:
      self._presence = target
    self.alpha = max(0.0, self._presence * wave)
    if self.alpha <= 0.0 and self._presence <= 0.0:
      self.kind = KIND_NONE
    if self.kind == KIND_BLINKER:
      self.centre, self.extent = 0.5, 1.0
    else:
      self.centre, self.extent = BSD_CENTRE + self._slide * 0.5, BSD_EXTENT


def _side(rect, left: bool, rgb: tuple[int, int, int], alpha: float, centre: float, extent: float) -> None:
  a0 = _clamp(alpha, 0.0, 1.0)
  if a0 <= 0.0 or extent <= 0.0:
    return
  h = rect.height * _clamp(extent, 0.0, 1.0)
  top = rect.y + rect.height * centre - h * 0.5
  slice_h = h / SIDE_SLICES
  depth = min(SIDE_DEPTH, int(rect.width) // 3)
  x0 = int(rect.x if left else rect.x + rect.width - depth)
  blank = rl.Color(rgb[0], rgb[1], rgb[2], 0)
  for i in range(SIDE_SLICES):
    y = top + slice_h * i
    if y + slice_h < rect.y or y > rect.y + rect.height:
      continue
    a = int(a0 * (0.5 - 0.5 * math.cos(2.0 * math.pi * (i + 0.5) / SIDE_SLICES)) * 255)
    if a <= 0:
      continue
    edge = rl.Color(rgb[0], rgb[1], rgb[2], a)
    if left:
      rl.draw_rectangle_gradient_h(x0, int(y), depth, max(1, int(slice_h) + 1), edge, blank)
    else:
      rl.draw_rectangle_gradient_h(x0, int(y), depth, max(1, int(slice_h) + 1), blank, edge)


def status_rgb(*, lat_active: bool, long_active: bool, override: bool) -> tuple[int, int, int]:
  if override and (lat_active or long_active):
    return COLOR_OVERRIDE
  if lat_active and long_active:
    return COLOR_FULL
  if lat_active:
    return COLOR_MADS_LAT
  if long_active:
    return COLOR_LONG_ONLY
  return COLOR_DISENGAGED


class EdgeGlow:
  def __init__(self):
    self._left, self._right = SideSignal(), SideSignal()
    self._t: float | None = None
    self._breath = 0.0

  def render(self, rect, *, lat_active: bool, long_active: bool, override: bool,
             left_blinker: bool, right_blinker: bool, left_bsd: bool, right_bsd: bool,
             time_s: float) -> None:
    try:
      dt = 0.0 if self._t is None else time_s - self._t
      self._t = time_s
      dt = dt if math.isfinite(dt) and 0.0 < dt < 0.25 else 0.0
      self._breath = (self._breath + dt) % 8.0
      intensity = 1.0
      if override and (lat_active or long_active):
        intensity = 0.86 + 0.24 * (0.5 + 0.5 * math.sin(self._breath * math.pi / 1.3))
      rgb = status_rgb(lat_active=lat_active, long_active=long_active, override=override)
      _edges(rect, VIG_DEPTH, (0, 0, 0), VIG_ALPHA)
      _edges(rect, GLOW_DEPTH, rgb, _clamp(GLOW_ALPHA * intensity, 0.0, 1.0))
      self._left.update(dt, bool(left_blinker), bool(left_bsd))
      self._right.update(dt, bool(right_blinker), bool(right_bsd))
      for s, left in ((self._left, True), (self._right, False)):
        if s.kind != KIND_NONE and s.alpha > 0.0:
          _side(rect, left, HALT if s.kind == KIND_BSD else ATTENTION, s.alpha, s.centre, s.extent)
    except Exception:
      pass
