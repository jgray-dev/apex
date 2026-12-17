#!/usr/bin/env python3
"""Apex OSM mapd supervisor & monotonic speed-limit publisher.

Supervises pfeiferj/openpilot-mapd (prebuilt Go binary, zero compilation) at
/data/media/0/osm/mapd, feeds Openpilot 1.0 GPS/bearing into /dev/shm/params/d/LastGPSPosition,
and publishes fresh monotonic-stamped speed limits to /dev/shm/apex_map for SLA and HUD.
"""
from __future__ import annotations

import json
import math
import os
import shutil
import stat
import subprocess
import time
from pathlib import Path
from urllib.request import urlopen

import openpilot.cereal.messaging as messaging
from openpilot.apex import CONFIG_DIR, load_config
from openpilot.apex.sla.shm import write_map_speed
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog

MAPD_VERSION = "v1.12.0"
MAPD_URL = f"https://github.com/pfeiferj/openpilot-mapd/releases/download/{MAPD_VERSION}/mapd"
OSM_ROOT = Path(os.environ.get("APEX_OSM_ROOT", "/data/media/0/osm"))
MAPD_BIN = OSM_ROOT / "mapd"
MAPD_VER_FILE = OSM_ROOT / "mapd_version"
MEM_PARAMS_DIR = Path("/dev/shm/params/d")
OSM_UPDATE_FLAG = CONFIG_DIR / "osm_update_requested"
OSM_DOWNLOADED_TS = CONFIG_DIR / "osm_downloaded_ts"
OSM_IN_PROGRESS = CONFIG_DIR / "osm_download_in_progress"  # region mapd is fetching: a reboot or drive mid-download resumes it
OSM_TILES = OSM_ROOT / "offline"

EARTH_RADIUS_M = 6371000.0


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dp = math.radians(lat2 - lat1)
  dl = math.radians(lon2 - lon1)
  a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
  return 2.0 * EARTH_RADIUS_M * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def _write_mem(key: str, text: str) -> None:
  try:
    MEM_PARAMS_DIR.mkdir(parents=True, exist_ok=True)
    tmp = MEM_PARAMS_DIR / f".{key}.{os.getpid()}.tmp"
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, MEM_PARAMS_DIR / key)
  except OSError:
    pass


def _read_mem(key: str) -> str:
  try:
    return (MEM_PARAMS_DIR / key).read_text(encoding="utf-8").strip()
  except OSError:
    return ""


def ensure_mapd_binary() -> bool:
  """Ensure prebuilt mapd binary exists; download if missing and online."""
  try:
    OSM_ROOT.mkdir(parents=True, exist_ok=True)
    if MAPD_BIN.is_file() and os.access(MAPD_BIN, os.X_OK):
      if MAPD_VER_FILE.is_file() and MAPD_VER_FILE.read_text(encoding="utf-8").strip() == MAPD_VERSION:
        return True
      # Existing executable from Funnypilot works immediately; update only when requested
      if not MAPD_VER_FILE.exists():
        return True
    tmp = MAPD_BIN.with_suffix(".tmp")
    with urlopen(MAPD_URL, timeout=30) as resp:
      data = resp.read()
    tmp.write_bytes(data)
    os.chmod(tmp, stat.S_IMODE(os.lstat(tmp).st_mode) | stat.S_IEXEC)
    os.replace(tmp, MAPD_BIN)
    MAPD_VER_FILE.write_text(MAPD_VERSION, encoding="utf-8")
    cloudlog.info(f"apex/mapd: downloaded {MAPD_VERSION}")
    return True
  except Exception:
    return MAPD_BIN.is_file() and os.access(MAPD_BIN, os.X_OK)


def request_osm_download(state: str | None = None) -> None:
  """Queue an OSM region refresh for mapd (safe from Web UI or auto_updater)."""
  CONFIG_DIR.mkdir(parents=True, exist_ok=True)
  region = state or str(load_config().get("osm_state", "US"))
  OSM_UPDATE_FLAG.write_text(region, encoding="utf-8")


def resume_interrupted_download() -> None:
  """At start: ask again for what the last run never finished. A build before 1.0.1 recorded the time it asked, not the
  time it finished, so no tiles on disk means never downloaded whatever the record says."""
  try:
    if OSM_IN_PROGRESS.is_file() and not OSM_UPDATE_FLAG.is_file():
      request_osm_download(OSM_IN_PROGRESS.read_text(encoding="utf-8").strip() or None)
    if not OSM_TILES.is_dir():
      OSM_DOWNLOADED_TS.unlink(missing_ok=True)
  except OSError:
    pass


_asked_at = 0.0
_asks = 0


def _ask_mapd(region: str) -> None:
  global _asked_at, _asks
  everywhere = region.upper() in ("US", "ALL", "")
  payload = json.dumps({"nations": ["US"] if everywhere else [], "states": [] if everywhere else [region.upper()]})
  _write_mem("OSMDownloadLocations", payload)
  _asked_at = time.monotonic()
  _asks += 1
  cloudlog.warning(f"apex/mapd: queued OSM map download {payload}")


def _note_finished_download() -> None:
  """mapd empties its request once it has fetched everything. It also writes it empty while idle, so one gone within
  seconds was overwritten before mapd saw it: ask again."""
  global _asks
  if not OSM_IN_PROGRESS.is_file() or _read_mem("OSMDownloadLocations"):
    return
  try:
    if time.monotonic() - _asked_at < 3.0 and _asks < 5:
      _ask_mapd(OSM_IN_PROGRESS.read_text(encoding="utf-8").strip())
      return
    _asks = 0
    if not OSM_TILES.is_dir():
      return
    OSM_IN_PROGRESS.unlink(missing_ok=True)
    OSM_DOWNLOADED_TS.write_text(str(time.time()), encoding="utf-8")
    cloudlog.warning("apex/mapd: OSM map download finished")
  except OSError:
    pass


def _process_pending_download() -> None:
  if not OSM_UPDATE_FLAG.is_file():
    _note_finished_download()
    return
  try:
    region = OSM_UPDATE_FLAG.read_text(encoding="utf-8").strip() or "US"
    OSM_IN_PROGRESS.write_text(region, encoding="utf-8")
    OSM_UPDATE_FLAG.unlink(missing_ok=True)
  except OSError:
    return
  _ask_mapd(region)


def main() -> None:
  params = Params()
  gps_svc = get_gps_location_service(params)
  sm = messaging.SubMaster([gps_svc, "deviceMotion"], ignore_alive=[gps_svc, "deviceMotion"])

  proc: subprocess.Popen | None = None
  last_dl_try = 0.0
  rk = Ratekeeper(2, print_delay_threshold=None)

  try:
    while True:
      now = time.monotonic()
      if (proc is None or proc.poll() is not None) and (now - last_dl_try) > 30.0:
        last_dl_try = now
        if ensure_mapd_binary():
          try:
            _write_mem("OSMDownloadBounds", _read_mem("OSMDownloadBounds"))
            proc = subprocess.Popen([str(MAPD_BIN)], cwd=str(OSM_ROOT))
            cloudlog.info("apex/mapd: started mapd binary")
            resume_interrupted_download()
          except Exception:
            cloudlog.exception("apex/mapd: failed to launch mapd")

      _process_pending_download()
      sm.update(0)

      lat = lon = bearing = None
      if sm.seen[gps_svc] and sm.alive[gps_svc]:
        gps = sm[gps_svc]
        if getattr(gps, "hasFix", False):
          lat = float(gps.latitude)
          lon = float(gps.longitude)
          bearing = float(getattr(gps, "bearingDeg", 0.0))

      if lat is not None and lon is not None and math.isfinite(lat) and math.isfinite(lon):
        pos = {"latitude": lat, "longitude": lon, "bearing": bearing or 0.0}
        _write_mem("LastGPSPosition", json.dumps(pos))

        mapd_alive = proc is not None and proc.poll() is None
        limit_path = MEM_PARAMS_DIR / "MapSpeedLimit"
        limit_fresh = False
        try:
          limit_fresh = mapd_alive and (time.time() - limit_path.stat().st_mtime) <= 15.0
        except OSError:
          limit_fresh = False

        raw_limit = _read_mem("MapSpeedLimit") if limit_fresh else ""
        try:
          cur_limit = float(raw_limit) if raw_limit else 0.0
        except ValueError:
          cur_limit = 0.0

        next_limit = 0.0
        next_dist = 0.0
        raw_next = _read_mem("NextMapSpeedLimit")
        if raw_next:
          try:
            nd = json.loads(raw_next)
            next_limit = float(nd.get("speedlimit", 0.0) or 0.0)
            nlat = nd.get("latitude")
            nlon = nd.get("longitude")
            if next_limit > 0.0 and nlat is not None and nlon is not None:
              next_dist = haversine_m(lat, lon, float(nlat), float(nlon))
          except (ValueError, TypeError):
            pass

        road_name = _read_mem("RoadName")
        write_map_speed(
          valid=cur_limit > 0.0,
          speed_limit=cur_limit,
          next_speed_limit=next_limit,
          next_distance=next_dist,
          road_name=road_name,
        )
      else:
        write_map_speed(valid=False, speed_limit=0.0, next_speed_limit=0.0, next_distance=0.0)

      rk.keep_time()
  finally:
    if proc is not None and proc.poll() is None:
      proc.terminate()
      try:
        proc.wait(timeout=3)
      except subprocess.TimeoutExpired:
        proc.kill()


if __name__ == "__main__":
  main()
