"""Apex onroad HUD overlays: CAN Brake-Lamp Dot, SLA Speed Sign, Jetlink Pill, Quiet Alerts."""
from __future__ import annotations

import math
import time

import raylib_nb as rl

from openpilot import apex
from openpilot.apex.brake_light_shm import read_brake_light
from openpilot.apex.jetlink.adapter import link_on
from openpilot.apex.jetlink.status import JetlinkStatusFeed
from openpilot.apex.sla.shm import read_sla_state
from openpilot.common.constants import CV
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

# E3: Quiet routine notices (keeps every fault, calibration, no-entry, FCW, and takeover alert)
QUIET_ALERT_PREFIXES = (
  "preLaneChangeLeft/",
  "preLaneChangeRight/",
  "laneChange/",
  "personalityChanged/",
  "userBookmark/",
  "userBookmarkNotPaired/",
  "startup/",
  "startupMaster/",
  "reverseGear/",
  "speedTooHigh/",
)


def is_quiet_alert(alert_type: str, status: int) -> bool:
  """True if an alert should be suppressed for UI peace (never silences critical alerts)."""
  if not apex.QUIET_ALERTS:
    return False
  # AlertStatus.critical == 2 -> NEVER suppress
  if status >= 2:
    return False
  at = str(alert_type or "")
  return any(at.startswith(p) for p in QUIET_ALERT_PREFIXES)


class ApexHudOverlays:
  """Draws the CAN brake-lamp dot, text-free SLA speed sign, and Jetlink status pill."""

  def __init__(self):
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._font_semi = gui_app.font(FontWeight.SEMI_BOLD)
    self._jetlink_feed = JetlinkStatusFeed()
    self._last_cfg_t = 0.0
    self._brake_cache: bool | None = None
    self._brake_t = 0.0
    self._sla_t = 0.0
    self._sla = read_sla_state()

  def render(self, rect, sm, is_metric: bool) -> None:
    now = time.monotonic()
    if now - self._last_cfg_t >= 2.0:
      self._last_cfg_t = now
      self._jetlink_feed.set_enabled(link_on())

    self._draw_brake_dot(rect, sm, now)
    self._draw_sla_sign(rect, is_metric, now)
    self._draw_jetlink_pill(rect)

  def _draw_brake_dot(self, rect, sm, now: float) -> None:
    """Bottom-left longitudinal status dot: RED on real CAN TCS13.BrakeLight, GREEN on throttle, GRAY on coast."""
    try:
      if now - self._brake_t >= 0.05:
        self._brake_cache = read_brake_light()
        self._brake_t = now

      brake_on = self._brake_cache
      if brake_on is None:
        brake_on = bool(sm["carState"].brakePressed)

      long_active = bool(sm["carControl"].longActive)
      accel = float(sm["carControl"].actuators.accel) if long_active else 0.0

      if brake_on:
        color = rl.Color(0xFF, 0x45, 0x3A, 235)   # bright red: brake lamp lit
        ring = rl.Color(0xFF, 0x45, 0x3A, 90)
      elif long_active and accel > 0.10:
        color = rl.Color(0x30, 0xD1, 0x58, 225)   # green: commanding throttle
        ring = rl.Color(0x30, 0xD1, 0x58, 70)
      else:
        color = rl.Color(0x8E, 0x96, 0x9E, 175)   # muted gray: coast / off
        ring = rl.Color(0x8E, 0x96, 0x9E, 45)

      cx = rect.x + 76
      cy = rect.y + rect.height - 76
      rl.draw_circle_v(rl.Vector2(cx, cy), 34.0, rl.Color(12, 14, 18, 175))
      rl.draw_circle_v(rl.Vector2(cx, cy), 26.0, ring)
      rl.draw_circle_v(rl.Vector2(cx, cy), 17.0, color)
    except Exception:
      pass

  def _draw_sla_sign(self, rect, is_metric: bool, now: float) -> None:
    """Text-free SLA speed sign under MAX box with 400 m countdown halo + tap-to-adopt chevron."""
    try:
      if now - self._sla_t >= 0.05:
        self._sla = read_sla_state()
        self._sla_t = now
      sla = self._sla
      if not sla.valid or sla.speed_limit <= 0.0:
        return

      conv = CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH
      limit_disp = int(round(sla.speed_limit * conv))
      if limit_disp <= 0:
        return

      x = rect.x + 60
      y = rect.y + 270
      w, h = 172, 172
      sign_rect = rl.Rectangle(x, y, w, h)

      # Halo color: cyan when active, amber when preActive, neutral when inactive
      if sla.state in ("active", "adapting"):
        border = rl.Color(0x38, 0xD4, 0xE8, 240)
      elif sla.state == "preActive":
        border = rl.Color(0xFF, 0xB4, 0x54, 245)
      else:
        border = rl.Color(255, 255, 255, 160)

      rl.draw_rectangle_rounded(sign_rect, 0.25, 10, rl.Color(15, 16, 20, 215))
      rl.draw_rectangle_rounded_lines_ex(sign_rect, 0.25, 10, 7, border)

      # Current speed limit numeral
      txt = str(limit_disp)
      sz = measure_text_cached(self._font_bold, txt, 82)
      rl.draw_text_ex(
        self._font_bold,
        txt,
        rl.Vector2(x + (w - sz.x) / 2, y + (h - sz.y) / 2 - 4),
        82,
        0,
        rl.WHITE,
      )

      # Pre-active tap-to-adopt directional chevron
      if sla.state == "preActive" and (sla.req_plus or sla.req_minus):
        cx = x + w + 28
        cy = y + h / 2
        amber = rl.Color(0xFF, 0xB4, 0x54, 245)
        if sla.req_plus:
          rl.draw_triangle(rl.Vector2(cx, cy - 22), rl.Vector2(cx - 18, cy + 12), rl.Vector2(cx + 18, cy + 12), amber)
        else:
          rl.draw_triangle(rl.Vector2(cx - 18, cy - 12), rl.Vector2(cx, cy + 22), rl.Vector2(cx + 18, cy - 12), amber)

      # Upcoming speed limit chip + 400 m countdown bar
      if sla.next_limit > 0.0 and 0.0 < sla.next_distance <= 400.0:
        next_disp = int(round(sla.next_limit * conv))
        if next_disp > 0 and next_disp != limit_disp:
          lower = next_disp < limit_disp
          chip_col = rl.Color(0xFF, 0x5A, 0x52, 235) if lower else rl.Color(0x30, 0xD1, 0x58, 235)
          cx = x + w + 18
          cy = y + 26
          cw, ch = 108, 120
          chip_rect = rl.Rectangle(cx, cy, cw, ch)
          rl.draw_rectangle_rounded(chip_rect, 0.28, 8, rl.Color(15, 16, 20, 210))
          rl.draw_rectangle_rounded_lines_ex(chip_rect, 0.28, 8, 5, chip_col)
          ntxt = str(next_disp)
          nsz = measure_text_cached(self._font_bold, ntxt, 54)
          rl.draw_text_ex(self._font_bold, ntxt, rl.Vector2(cx + (cw - nsz.x) / 2, cy + 18), 54, 0, rl.WHITE)
          # Progress bar showing approach within 400 m
          frac = max(0.0, min(1.0, 1.0 - sla.next_distance / 400.0))
          rl.draw_rectangle(int(cx + 12), int(cy + ch - 20), int((cw - 24) * frac), 8, chip_col)
    except Exception:
      pass

  def _draw_jetlink_pill(self, rect) -> None:
    """Compact top-right Jetlink status pill (BIG + ms latency / SMALL / connecting)."""
    try:
      st = self._jetlink_feed.snapshot()
      if st.state == "off":
        return

      if st.state == "active":
        dot = rl.Color(0x30, 0xD1, 0x58, 255)
        label = f"BIG  {st.latency_ms:.0f}ms" if st.latency_ms is not None else "BIG"
      elif st.state in ("ready", "connecting", "connected"):
        dot = rl.Color(0xFF, 0xB4, 0x54, 255)
        label = "BIG READY" if st.state == "ready" else "JETLINK"
      else:
        dot = rl.Color(0x8E, 0x96, 0x9E, 220)
        label = "SMALL"

      tw = measure_text_cached(self._font_semi, label, 28).x
      pw = max(175.0, tw + 74.0)
      ph = 56.0
      px = rect.x + rect.width - pw - 56.0
      py = rect.y + 46.0
      pill = rl.Rectangle(px, py, pw, ph)
      rl.draw_rectangle_rounded(pill, 0.9, 12, rl.Color(15, 16, 22, 200))
      rl.draw_rectangle_rounded_lines_ex(pill, 0.9, 12, 2, rl.Color(255, 255, 255, 45))
      rl.draw_circle_v(rl.Vector2(px + 28, py + ph / 2), 8.0, dot)
      rl.draw_text_ex(self._font_semi, label, rl.Vector2(px + 48, py + 14), 28, 0, rl.WHITE)
    except Exception:
      pass
