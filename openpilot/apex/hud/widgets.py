"""Apex onroad HUD overlays: CAN Brake-Lamp Dot, SLA Speed Sign, Big-Model Icon, Quiet Alerts."""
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

# E3: Quiet routine notices (keeps every fault, calibration, no-entry, FCW, speedTooHigh banner, and takeover alert)
QUIET_ALERT_PREFIXES = (
  "preLaneChangeLeft/",
  "preLaneChangeRight/",
  "laneChange/",
  "personalityChanged/",
  "userBookmark/",
  "userBookmarkNotPaired/",
  "startup/",
  "startupMaster/",
  "reverseGear/permanent",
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
  """Draws the CAN brake-lamp dot, text-free SLA speed sign, and minimal big-model icon (comma 3X layout)."""

  def __init__(self):
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._font_semi = gui_app.font(FontWeight.SEMI_BOLD)
    self._jetlink_feed = JetlinkStatusFeed()
    self._last_cfg_t = 0.0
    self._show_brake_dot = True
    self._brake_cache: bool | None = None
    self._brake_t = 0.0
    self._sla_t = 0.0
    self._sla = read_sla_state()

  def render(self, rect, sm, is_metric: bool) -> None:
    now = time.monotonic()
    if now - self._last_cfg_t >= 5.0:
      self._last_cfg_t = now
      self._jetlink_feed.set_enabled(link_on())
      self._show_brake_dot = bool(apex.load_config().get("brake_dot", True))

    if self._show_brake_dot:
      self._draw_brake_dot(rect, sm, now)
    self._draw_sla_sign(rect, is_metric, now)
    self._draw_big_model_icon(rect, sm)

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

      # Pre-active tap-to-adopt directional chevron (centered below sign so it never overlaps upcoming chip)
      if sla.state == "preActive" and (sla.req_plus or sla.req_minus):
        cx = float(x + w / 2)
        cy = float(y + h + 28)
        amber = rl.Color(0xFF, 0xB4, 0x54, 245)
        if sla.req_plus:
          rl.draw_triangle_fan([(cx, cy - 18.0), (cx - 18.0, cy + 12.0), (cx + 18.0, cy + 12.0)], 3, amber)
        else:
          rl.draw_triangle_fan([(cx - 18.0, cy - 12.0), (cx, cy + 18.0), (cx + 18.0, cy - 12.0)], 3, amber)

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

  def _draw_big_model_icon(self, rect, sm) -> None:
    """Minimal top-right big-model icon (comma 3X 2160x1080): hidden on small model,
    crisp 4-point cyan-mint spark medallion when a big model is actively driving."""
    try:
      model_alive = False
      big_active = False
      try:
        model_alive = bool(sm.alive["modelV2"] and sm.seen["modelV2"]) if hasattr(sm, "alive") and hasattr(sm, "seen") else True
        big_active = model_alive and bool(getattr(sm["modelV2"], "big", False))
      except Exception:
        big_active = False
      if not big_active and model_alive:
        st = self._jetlink_feed.snapshot()
        big_active = st.state == "active"
      if not big_active:
        return

      # Top-right corner of comma 3X display, mirroring the bottom-left brake dot medallion
      cx = float(rect.x + rect.width - 88.0)
      cy = float(rect.y + 88.0)
      # Dark translucent medallion + subtle cyan-mint halo
      rl.draw_circle_v(rl.Vector2(cx, cy), 34.0, rl.Color(12, 14, 18, 175))
      rl.draw_circle_v(rl.Vector2(cx, cy), 31.0, rl.Color(0x5C, 0xE1, 0xE6, 48))
      rl.draw_circle_v(rl.Vector2(cx, cy), 28.0, rl.Color(12, 14, 18, 185))

      # Crisp 4-point neural star / spark using raylib_nb.draw_triangle_fan (CCW screen winding)
      spark = rl.Color(0x6E, 0xF3, 0xD6, 245)
      outer = 17.0
      waist = 4.5
      # Top point
      rl.draw_triangle_fan([(cx, cy - outer), (cx - waist, cy), (cx + waist, cy)], 3, spark)
      # Bottom point
      rl.draw_triangle_fan([(cx - waist, cy), (cx, cy + outer), (cx + waist, cy)], 3, spark)
      # Left point
      rl.draw_triangle_fan([(cx - outer, cy), (cx, cy + waist), (cx, cy - waist)], 3, spark)
      # Right point
      rl.draw_triangle_fan([(cx + outer, cy), (cx, cy - waist), (cx, cy + waist)], 3, spark)
      # Bright core glint
      rl.draw_circle_v(rl.Vector2(cx, cy), 3.2, rl.Color(245, 255, 252, 255))
    except Exception:
      pass
