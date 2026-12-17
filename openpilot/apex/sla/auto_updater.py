#!/usr/bin/env python3
"""Apex offroad Wi-Fi auto-updater (maps + mapd + models while parked & online).

Runs only while offroad (`only_offroad` in process_config.py). After 15 minutes of
continuous Wi-Fi connectivity:
  - Refreshes OSM map database if >= 7 days old (rate-limited so local maps are never wiped often).
  - Ensures mapd binary is up to date.
  - Refreshes Jetlink model catalog/metadata if Jetlink is enabled.
"""
from __future__ import annotations

import time

from openpilot.apex import load_config
from openpilot.apex.sla.mapd_manager import OSM_DOWNLOADED_TS, OSM_IN_PROGRESS, OSM_UPDATE_FLAG, ensure_mapd_binary, request_osm_download
from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog

OFFROAD_WIFI_MIN_S = 15 * 60
FIRST_MAPS_WIFI_S = 30  # no maps at all means no speed limits: don't wait for a long stop
OSM_MIN_REFRESH_S = 7 * 24 * 3600


class OffroadAutoUpdater:
  def __init__(self) -> None:
    self.sm = messaging.SubMaster(["deviceState"])
    self.wifi_connected_since: float | None = None
    self.last_trigger_mono: float | None = None

  def _on_wifi(self) -> bool:
    self.sm.update(0)
    if not self.sm.valid["deviceState"]:
      return False
    return self.sm["deviceState"].networkType == log.DeviceState.NetworkType.wifi

  def _osm_age_s(self) -> float:
    try:
      raw = OSM_DOWNLOADED_TS.read_text(encoding="utf-8").strip()
      return max(0.0, time.time() - float(raw)) if raw else float("inf")
    except (OSError, ValueError):
      return float("inf")

  def _refresh_maps(self) -> None:
    age = self._osm_age_s()
    if age < OSM_MIN_REFRESH_S or OSM_IN_PROGRESS.is_file() or OSM_UPDATE_FLAG.is_file():
      return
    cloudlog.info(f"apex/auto_updater: OSM maps {age / 86400.0:.1f}d old, queueing refresh")
    ensure_mapd_binary()
    request_osm_download()

  def _refresh_models(self) -> None:
    try:
      from openpilot.apex.jetlink.adapter import hooks, link_on
      if link_on():
        # Touching hooks().status() lets Jetlink refresh offroad model index if needed
        hooks().status()
    except Exception:
      pass

  def step(self) -> None:
    if not load_config().get("auto_update_offroad", True):
      return
    now = time.monotonic()
    if not self._on_wifi():
      self.wifi_connected_since = None
      return
    if self.wifi_connected_since is None:
      self.wifi_connected_since = now
    no_maps = not OSM_DOWNLOADED_TS.is_file()
    if (now - self.wifi_connected_since) < (FIRST_MAPS_WIFI_S if no_maps else OFFROAD_WIFI_MIN_S):
      return
    if self.last_trigger_mono is not None and (now - self.last_trigger_mono) < OFFROAD_WIFI_MIN_S:
      return
    self.last_trigger_mono = now
    self._refresh_maps()
    self._refresh_models()

  def run(self) -> None:
    rk = Ratekeeper(1, print_delay_threshold=None)
    while True:
      try:
        self.step()
      except Exception:
        cloudlog.exception("apex/auto_updater error")
      rk.keep_time()


def main() -> None:
  OffroadAutoUpdater().run()


if __name__ == "__main__":
  main()
