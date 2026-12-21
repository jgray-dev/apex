"""Apex onroad HUD overlays: CAN Brake-Lamp Dot, speed limit sign + SLA state, steering resume meter, Big-Model Icon, Quiet Alerts."""
from __future__ import annotations

import time

import raylib_nb as rl

from openpilot import apex
from openpilot.apex.brake_light_shm import read_brake_light
from openpilot.apex.jetlink.adapter import link_on
from openpilot.apex.jetlink.status import JetlinkStatusFeed
from openpilot.apex.lateral.resume_shm import ResumeSnapshot, read_resume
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


NEXT_LIMIT_RANGE_M = 400.0  # show the next limit this close
NEXT_STRIP_H = 84           # px added to the sign for it
PRE_ACTIVE_WINDOW_S = 2.0   # matches speed_limit_assist.PRE_ACTIVE_WINDOW (no import: the UI stays off car code)
SLA_RIPPLE_S = 1.2
SIGN_WHITE = (255, 255, 255, 255)
SIGN_BLACK = (0, 0, 0, 255)
SIGN_GREY = (90, 90, 90, 255)
SIGN_RED = (235, 32, 32, 255)
SIGN_GREEN = (30, 150, 70, 255)
SLA_TEAL = (0x00, 0xB4, 0xA0, 235)
SLA_AMBER = (0xFF, 0xB4, 0x54, 245)
SIGN_RADIUS = 0.35 * 172 / 2  # px corner radius of the US sign

# Steering resume meter (after the blinker): colors from the edge glow, so it reads as the same system
RESUME_LAT = (0x1D, 0x9B, 0xC6)    # edge_glow.COLOR_MADS_LAT: steering
RESUME_FULL = (0x16, 0x9F, 0x52)   # edge_glow.COLOR_FULL: steering + ACC
RESUME_W, RESUME_H = 520, 72
RESUME_BOTTOM = 44                 # px above the bottom of the camera view
RESUME_FADE_IN_S = 0.12
RESUME_DONE_S = 0.6                # full bar fades out this long after steering is back
RESUME_EASE_S = 0.06

METER_TO_FOOT = 3.28084
METER_TO_MILE = 0.000621371


def format_distance(d: float, is_metric: bool) -> str:
  """Same rounding as sunnypilot's speed limit sign."""
  if is_metric:
    if d < 50:
      return "Near"
    if d >= 1000:
      return f"{d / 1000:.1f} km"
    return f"{int(round(d, -1) if d < 200 else round(d, -2))} m"
  ft = d * METER_TO_FOOT
  if ft < 100:
    return "Near"
  if ft >= 900:
    return f"{d * METER_TO_MILE:.1f} mi"
  if ft < 500:
    return f"{int(round(ft / 50) * 50)} ft"
  return f"{int(round(ft / 100) * 100)} ft"


class ApexHudOverlays:
  """Draws the CAN brake-lamp dot, the speed limit sign with SLA state, and the big-model icon (comma 3X layout)."""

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
    self._sla_was_active = False
    self._sla_active_since = -100.0
    self._is_metric = False
    self._resume = ResumeSnapshot()
    self._resume_t = 0.0
    self._resume_shown = 0.0       # eased fill
    self._resume_since = -100.0    # when the window opened
    self._resume_was_active = False
    self._resume_frame_t = 0.0

  def render(self, rect, sm, is_metric: bool) -> None:
    now = time.monotonic()
    if now - self._last_cfg_t >= 5.0:
      self._last_cfg_t = now
      self._jetlink_feed.set_enabled(link_on())
      self._show_brake_dot = bool(apex.load_config().get("brake_dot", True))

    self._is_metric = bool(is_metric)
    if self._show_brake_dot:
      self._draw_brake_dot(rect, sm, now)
    self._draw_sla_sign(rect, is_metric, now)
    self._draw_resume_meter(rect, sm, now)
    self._draw_big_model_icon(rect, sm)

  def _draw_brake_dot(self, rect, sm, now: float) -> None:
    """Small bottom-left status dot: red on the real CAN brake lamp, green on throttle, dim gray on coast."""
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
        color = rl.Color(0xFF, 0x45, 0x3A, 235)
      elif long_active and accel > 0.10:
        color = rl.Color(0x30, 0xD1, 0x58, 220)
      else:
        color = rl.Color(0x8E, 0x96, 0x9E, 110)

      center = rl.Vector2(rect.x + 46, rect.y + rect.height - 46)
      rl.draw_circle_v(center, 13.0, rl.Color(0, 0, 0, 120))
      rl.draw_circle_v(center, 10.0, color)
    except Exception:
      pass

  def _draw_resume_meter(self, rect, sm, now: float) -> None:
    """After the blinker, while steering waits to come back: how close it is. Full = steering is back.

    The solid part is the model's confidence (ModelSettle), the faint part past it the timeout that brings steering
    back anyway, so the bar is never below how far through the wait it is. Hidden at every other time.
    """
    try:
      if now - self._resume_t >= 0.03:
        self._resume = read_resume()
        self._resume_t = now
      snap = self._resume
      dt = max(0.0, min(0.1, now - self._resume_frame_t))
      self._resume_frame_t = now
      done_for = now - snap.resumed_at if snap.resumed_at > 0.0 else 1e9
      active = snap.valid and snap.active
      done = snap.valid and not snap.active and 0.0 <= done_for < RESUME_DONE_S
      if active and not self._resume_was_active:
        self._resume_since = now
        self._resume_shown = snap.fill
      self._resume_was_active = active
      if not (active or done):
        self._resume_shown = 0.0
        return

      target = 1.0 if done else snap.fill
      self._resume_shown += (target - self._resume_shown) * min(1.0, dt / RESUME_EASE_S)
      fill = max(0.0, min(1.0, self._resume_shown))
      conf = 1.0 if done else min(fill, snap.conf)
      alpha = min(1.0, (now - self._resume_since) / RESUME_FADE_IN_S) if active else max(0.0, 1.0 - done_for / RESUME_DONE_S)
      if alpha <= 0.0:
        return

      long_active = False
      try:
        long_active = bool(sm["carControl"].longActive)
      except Exception:
        pass
      color = RESUME_FULL if done and long_active else RESUME_LAT
      panel = rl.Rectangle(rect.x + (rect.width - RESUME_W) / 2, rect.y + rect.height - RESUME_BOTTOM - RESUME_H, RESUME_W, RESUME_H)
      rl.draw_rectangle_rounded(panel, 0.5, 12, rl.Color(12, 14, 18, int(150 * alpha)))

      label = "Steering on" if done else "Steering resumes"
      pct = f"{int(round(fill * 100))}%"
      white = rl.Color(255, 255, 255, int(215 * alpha))
      size = 28
      ly = panel.y + 12
      rl.draw_text_ex(self._font_semi, label, rl.Vector2(panel.x + 26, ly), size, 0, white)
      pw = measure_text_cached(self._font_bold, pct, size).x
      rl.draw_text_ex(self._font_bold, pct, rl.Vector2(panel.x + panel.width - 26 - pw, ly), size, 0, white)

      bar = rl.Rectangle(panel.x + 26, panel.y + panel.height - 22, panel.width - 52, 9)
      rl.draw_rectangle_rounded(bar, 1.0, 8, rl.Color(255, 255, 255, int(40 * alpha)))
      if fill > conf + 0.005:  # the timeout's share: same color, faint
        rl.draw_rectangle_rounded(rl.Rectangle(bar.x, bar.y, max(bar.height, bar.width * fill), bar.height), 1.0, 8,
                                  rl.Color(color[0], color[1], color[2], int(110 * alpha)))
      if conf > 0.0:
        rl.draw_rectangle_rounded(rl.Rectangle(bar.x, bar.y, max(bar.height, bar.width * conf), bar.height), 1.0, 8,
                                  rl.Color(color[0], color[1], color[2], int(240 * alpha)))
    except Exception:
      pass

  # --- Speed limit sign (layout and look from sunnypilot's speed_limit.py, MIT) ---

  def _sign_rect(self, rect, is_metric: bool):
    # right of the MAX box, same height
    width = 200 if is_metric else 172
    return rl.Rectangle(rect.x + 60 + width + 30 - 6, rect.y + 45 - 6, width, 204 + 6 * 2)

  def _text_centered(self, font, text: str, size: int, cx: float, cy: float, color) -> None:
    sz = measure_text_cached(font, text, size)
    rl.draw_text_ex(font, text, rl.Vector2(cx - sz.x / 2, cy - sz.y / 2), size, 0, color)

  def _draw_sla_sign(self, rect, is_metric: bool, now: float) -> None:
    """The current limit on a real speed limit sign, the next one inside it, and what SLA is doing beside it."""
    try:
      if now - self._sla_t >= 0.05:
        self._sla = read_sla_state()
        self._sla_t = now
      sla = self._sla
      active = sla.valid and sla.state in ("active", "adapting")
      if active and not self._sla_was_active:
        self._sla_active_since = now
      self._sla_was_active = active
      if not sla.valid or sla.speed_limit <= 0.0:
        return

      conv = CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH
      limit_disp = int(round(sla.speed_limit * conv))
      if limit_disp <= 0:
        return

      next_disp = 0
      if sla.next_limit > 0.0 and 0.0 < sla.next_distance <= NEXT_LIMIT_RANGE_M:
        next_disp = int(round(sla.next_limit * conv))
        if next_disp == limit_disp:
          next_disp = 0

      pre_active = sla.state == "preActive"
      alpha = 1.0
      sign = self._sign_rect(rect, is_metric)

      if active:
        self._draw_sla_ring(sign, is_metric, next_disp > 0, now)
      elif pre_active:
        self._draw_ring(sign, is_metric, next_disp > 0, [(7.0, 1.0)], SLA_AMBER, 4)
      if is_metric:
        self._draw_vienna(sign, limit_disp, next_disp, sla.next_distance, alpha)
      else:
        self._draw_mutcd(sign, limit_disp, next_disp, sla.next_distance, alpha)

      side = rl.Rectangle(sign.x + sign.width + 18, sign.y, 112, sign.height)
      if pre_active:
        self._draw_sla_prompt(sign, side, sla)
      elif active:
        self._draw_sla_badge(side, sla.ratio)
    except Exception:
      pass

  @staticmethod
  def _a(c, alpha: float = 1.0):
    return rl.Color(c[0], c[1], c[2], int(c[3] * alpha))

  @staticmethod
  def _roundness(radius: float, r) -> float:
    """raylib rounds by the shorter side: keep the same corner radius whatever the height."""
    return max(0.0, min(1.0, radius / (min(r.width, r.height) / 2.0)))

  def _draw_mutcd(self, r, limit: int, nxt: int, nxt_dist: float, alpha: float) -> None:
    white, black = self._a(SIGN_WHITE, alpha), self._a(SIGN_BLACK, alpha)
    full = rl.Rectangle(r.x, r.y, r.width, r.height + (NEXT_STRIP_H if nxt else 0))
    radius = 0.35 * r.width / 2.0
    rl.draw_rectangle_rounded(full, self._roundness(radius, full), 10, white)
    inner = rl.Rectangle(full.x + 10, full.y + 10, full.width - 20, full.height - 20)
    rl.draw_rectangle_rounded_lines_ex(inner, self._roundness(radius - 10.0, inner), 10, 4, black)

    cx = r.x + r.width / 2
    self._text_centered(self._font_semi, "SPEED", 40, cx, r.y + 40, black)
    self._text_centered(self._font_semi, "LIMIT", 40, cx, r.y + 80, black)
    self._text_centered(self._font_bold, str(limit), 90, cx, r.y + 150, black)
    if nxt:
      top = r.y + r.height - 6
      rl.draw_rectangle(int(r.x + 22), int(top), int(r.width - 44), 3, self._a(SIGN_GREY, alpha))
      self._draw_next(cx, top + 28, top + 62, limit, nxt, nxt_dist, alpha, self._a(SIGN_BLACK, alpha), self._a(SIGN_GREY, alpha))

  def _draw_vienna(self, r, limit: int, nxt: int, nxt_dist: float, alpha: float) -> None:
    center = rl.Vector2(r.x + r.width / 2, r.y + r.height / 2)
    radius = (r.width + 18) / 2
    rl.draw_circle_v(center, radius, self._a(SIGN_WHITE, alpha))
    rl.draw_ring(center, radius * 0.75, radius, 0, 360, 36, self._a(SIGN_RED, alpha))
    txt = str(limit)
    self._text_centered(self._font_bold, txt, 70 if len(txt) >= 3 else 85, center.x, center.y, self._a(SIGN_BLACK, alpha))
    if nxt:  # a small plate hung under the sign
      plate = rl.Rectangle(r.x + 20, r.y + r.height + 14, r.width - 40, NEXT_STRIP_H - 8)
      rl.draw_rectangle_rounded(plate, 0.3, 8, self._a(SIGN_WHITE, alpha))
      self._draw_next(center.x, plate.y + 22, plate.y + 50, limit, nxt, nxt_dist, alpha,
                      self._a(SIGN_BLACK, alpha), self._a(SIGN_GREY, alpha))

  def _draw_next(self, cx: float, y_num: float, y_dist: float, limit: int, nxt: int, dist_m: float, alpha: float, ink, grey) -> None:
    """Next limit as a small arrow and number, distance under it."""
    txt = str(nxt)
    size = 40
    tw = measure_text_cached(self._font_bold, txt, size).x
    arrow_w, gap = 22.0, 8.0
    x0 = cx - (arrow_w + gap + tw) / 2
    ax = x0 + arrow_w / 2
    if nxt < limit:
      col = self._a(SIGN_RED, alpha)
      rl.draw_triangle_fan([(ax - 11.0, y_num - 7.0), (ax, y_num + 9.0), (ax + 11.0, y_num - 7.0)], 3, col)
    else:
      col = self._a(SIGN_GREEN, alpha)
      rl.draw_triangle_fan([(ax, y_num - 9.0), (ax - 11.0, y_num + 7.0), (ax + 11.0, y_num + 7.0)], 3, col)
    sz = measure_text_cached(self._font_bold, txt, size)
    rl.draw_text_ex(self._font_bold, txt, rl.Vector2(x0 + arrow_w + gap, y_num - sz.y / 2), size, 0, ink)
    self._text_centered(self._font_semi, format_distance(dist_m, self._is_metric), 26, cx, y_dist, grey)

  def _draw_sla_ring(self, sign, is_metric: bool, has_next: bool, now: float) -> None:
    """Teal outline around the sign while SLA drives the set speed, with a ripple when it takes over."""
    self._draw_ring(sign, is_metric, has_next, self._ring_layers(now), SLA_TEAL, 6)

  def _draw_ring(self, sign, is_metric: bool, has_next: bool, layers, color, width: float) -> None:
    h = sign.height + (NEXT_STRIP_H if has_next and not is_metric else 0)
    for grow, alpha in layers:
      if is_metric:
        center = rl.Vector2(sign.x + sign.width / 2, sign.y + sign.height / 2)
        radius = (sign.width + 18) / 2 + grow
        rl.draw_ring(center, radius - width, radius, 0, 360, 48, self._a(color, alpha))
        continue
      ring = rl.Rectangle(sign.x - grow, sign.y - grow, sign.width + 2 * grow, h + 2 * grow)
      rl.draw_rectangle_rounded_lines_ex(ring, self._roundness(SIGN_RADIUS + grow, ring), 10, width, self._a(color, alpha))

  def _ring_layers(self, now: float) -> list[tuple[float, float]]:
    layers = [(9.0, 1.0)]
    t = now - self._sla_active_since
    if 0.0 <= t < SLA_RIPPLE_S:
      f = t / SLA_RIPPLE_S
      layers.append((9.0 + 40.0 * f, 1.0 - f))
    return layers

  def _draw_sla_prompt(self, sign, side, sla) -> None:
    """Asking: the amber outline (drawn with the sign), a small arrow for the button to press, a thin bar for the time left."""
    amber = self._a(SLA_AMBER)
    cx = side.x + 22
    cy = sign.y + sign.height / 2
    if sla.req_plus:
      rl.draw_triangle_fan([(cx, cy - 14.0), (cx - 16.0, cy + 10.0), (cx + 16.0, cy + 10.0)], 3, amber)
    elif sla.req_minus:
      rl.draw_triangle_fan([(cx - 16.0, cy - 10.0), (cx, cy + 14.0), (cx + 16.0, cy - 10.0)], 3, amber)
    frac = max(0.0, min(1.0, sla.pre_active_left / PRE_ACTIVE_WINDOW_S))
    rl.draw_rectangle(int(cx - 22), int(cy + 32), int(44 * frac), 4, amber)

  def _draw_sla_badge(self, r, ratio: float) -> None:
    """On: a teal 'SLA' tab beside the sign, with the carried offset when there is one."""
    pct = round(ratio * 100.0)
    h = 104 if pct else 64
    badge = rl.Rectangle(r.x, r.y, r.width, h)
    rl.draw_rectangle_rounded(badge, 0.3, 10, self._a(SLA_TEAL))
    cx = r.x + r.width / 2
    self._text_centered(self._font_bold, "SLA", 38, cx, r.y + 32, rl.WHITE)
    if pct:
      self._text_centered(self._font_semi, f"{pct:+d}%", 32, cx, r.y + 74, rl.WHITE)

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
