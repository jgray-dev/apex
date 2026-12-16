"""Apex Jetlink status reader + latency writer for onroad HUD (non-blocking)."""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import threading
import time

STALE_NS = 2_500_000_000
LATENCY_RECORD = "/dev/shm/jetlink/apex_latency.json"
LATENCY_FRESH_S = 3.0
RUNNING = {"ready": "ready", "joining": "connecting", "retrying": "connecting"}
BUILDING = ("downloading", "download", "upload", "patch", "parse", "convert", "compile", "build")


@dataclass(frozen=True)
class JetlinkStatus:
  device: str = ""
  state: str = "off"     # off, disconnected, connected, connecting, ready, active, unavailable
  latency_ms: float | None = None
  port: str | None = None
  offer: bool = False
  building: bool = False
  model: str = ""


def _write_latency(model, path: str) -> None:
  timings = getattr(getattr(model, "client", None), "last_timings", None)
  total_us = timings[2] if isinstance(timings, (tuple, list)) and len(timings) == 3 else 0
  record = {
    "at": time.monotonic(),
    "server_ms": total_us / 1000.0 if isinstance(total_us, (int, float)) and total_us > 0 else None,
  }
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = f"{path}.tmp"
  with open(tmp, "w", encoding="utf-8") as f:
    json.dump(record, f)
  os.replace(tmp, path)


def start_latency_writer(model, path: str = LATENCY_RECORD, period: float = 1.0) -> threading.Thread:
  def run():
    while True:
      try:
        _write_latency(model, path)
      except Exception:
        pass
      time.sleep(period)
  t = threading.Thread(target=run, name="apex-jetlink-latency", daemon=True)
  t.start()
  return t


def read_latency(path: str = LATENCY_RECORD) -> float | None:
  try:
    with open(path, encoding="utf-8") as f:
      record = json.load(f)
    ms, at = record.get("server_ms"), record.get("at")
    fresh = isinstance(at, (int, float)) and 0 <= time.monotonic() - at < LATENCY_FRESH_S
    return float(ms) if fresh and isinstance(ms, (int, float)) and math.isfinite(ms) and ms > 0 else None
  except (OSError, ValueError, AttributeError):
    return None


def read_status() -> JetlinkStatus:
  from openpilot.apex.jetlink.adapter import hooks, link_on
  if not link_on():
    return JetlinkStatus()
  status = hooks().status()
  if status is None:
    return JetlinkStatus(state="unavailable")
  if not status.enabled:
    return JetlinkStatus()
  device = "iPhone" if status.mode == "ios" else "Phone"
  port = status.port_state if status.port_state in ("connected", "device") else None
  raw_model = getattr(status, "active_model", None) or getattr(status, "model", None)
  model = raw_model if isinstance(raw_model, str) else ""
  if not status.present:
    return JetlinkStatus(device, "disconnected", port=port, model=model)
  if status.active:
    return JetlinkStatus(device, "active", read_latency(), port, model=model)
  if status.reason:
    return JetlinkStatus(device, "unavailable", port=port, model=model)
  progress = status.progress if isinstance(status.progress, dict) else {}
  return JetlinkStatus(
    device,
    RUNNING.get(status.running, "ready" if status.ready else "connected"),
    port=port,
    offer=status.running == "ready",
    building=not status.ready and progress.get("code") in BUILDING,
    model=model,
  )


class JetlinkStatusFeed:
  """Background 1 Hz poller so the UI draw thread never does file IO."""

  def __init__(self, read=read_status, period: float = 1.0):
    self.read, self.period = read, period
    self._lock = threading.Lock()
    self._stop = threading.Event()
    self._thread: threading.Thread | None = None
    self._enabled = False
    self._status = JetlinkStatus()
    self._read_at = 0

  def set_enabled(self, enabled: bool) -> None:
    with self._lock:
      self._enabled = enabled
      if not enabled:
        self._status = JetlinkStatus()
    if enabled and self._thread is None:
      self._thread = threading.Thread(target=self._run, name="apex-jetlink-status", daemon=True)
      self._thread.start()

  def poll(self) -> None:
    with self._lock:
      if not self._enabled:
        return
    try:
      status = self.read()
    except Exception:
      status = JetlinkStatus(state="unavailable")
    with self._lock:
      if self._enabled:
        self._status = status
        self._read_at = time.monotonic_ns()

  def snapshot(self) -> JetlinkStatus:
    with self._lock:
      status, read_at = self._status, self._read_at
    if status.state != "off" and time.monotonic_ns() - read_at > STALE_NS:
      return JetlinkStatus(status.device, "unavailable")
    return status

  def _run(self) -> None:
    while not self._stop.is_set():
      self.poll()
      self._stop.wait(self.period)
