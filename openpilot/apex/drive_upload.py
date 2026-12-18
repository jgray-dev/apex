#!/usr/bin/env python3
"""Upload finished drives to the user's own Cloudflare Worker (R2 + D1) while the car is off and on Wi-Fi.

Same protocol and Worker as Funnypilot 3.7.13's harvester (`cloud/drives` in that repo):
  PUT /segments/<route>/<n>               manifest (sizes + SHA-256 of every 16 MiB part)
  PUT /segments/<route>/<n>/files/<f>/<i>  each part, R2 checks the hash while it streams
  POST /segments/<route>/<n>/complete      the Worker checks every part is there
A lost response is retried safely, and a finished segment only accepts the same manifest again.

Idle until /data/apex/drives_cloud.json (or Funnypilot's /data/funnypilot_harvest/cloud.json) holds
{"endpoint": "https://...", "token": "..."}. Neither is in git: the repo is public.

Uploads logs (rlog, qlog) and the small preview video (qcamera) by default. Full road video only with
"drive_upload_video": true in /data/apex/config.json. Cabin video and audio are never read.

Never touches messaging. Runs at nice 19 on the non-control cores, only with the car off (IsOffroad),
on Wi-Fi that is not metered (a phone hotspot usually is; "drive_upload_metered": true allows it), and
re-checks that before every request, so it stops within one request of the car starting.
"""
from __future__ import annotations

import errno
import hashlib
import json
import os
import subprocess
import time
from pathlib import Path
from urllib.parse import quote

CONFIG_PATHS = (Path("/data/apex/drives_cloud.json"), Path("/data/funnypilot_harvest/cloud.json"))
STATUS_PATH = Path("/dev/shm/apex_drive_upload.json")
OFFROAD_PARAM = Path("/data/params/d/IsOffroad")
MARK = "user.apex_uploaded"

LOG_FILES = ("rlog.zst", "qlog.zst", "qcamera.ts")
VIDEO_FILES = ("fcamera.hevc", "ecamera.hevc")
PART = 16 * 1024 * 1024
MAX_FILE = 1024 * 1024 * 1024
QUIET_S = 30.0        # a segment written to in the last 30 s is still open
TIMEOUT = (5, 60)
GATE_S = 2.0
IDLE_S = 15.0
RETRY_S = 60.0
SKIP_S = 3600.0       # a segment that failed 5 times in a row waits an hour
MAX_FAILURES = 5
GRACE_DAYS = 30       # the 7-day expiry waits this long for an upload, never free-space pressure


class Conflict(Exception):
  """The cloud already holds a complete, different copy of this segment."""


def read_config(paths=CONFIG_PATHS) -> dict:
  for p in paths:
    try:
      cfg = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
      continue
    if isinstance(cfg, dict) and str(cfg.get("endpoint", "")).startswith("https://") and cfg.get("token"):
      return cfg
  return {}


def linked(paths=CONFIG_PATHS) -> bool:
  return bool(read_config(paths))


def save_config(endpoint: str, token: str, path: Path = CONFIG_PATHS[0]) -> None:
  if not endpoint.startswith("https://") or not token:
    raise ValueError("endpoint must be https and token must be set")
  path.parent.mkdir(parents=True, exist_ok=True)
  tmp = path.with_suffix(".tmp")
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  with os.fdopen(fd, "w") as f:
    json.dump({"endpoint": endpoint.rstrip("/"), "token": token}, f)
  os.replace(tmp, path)


# --- segments ---

def segment_route(name: str) -> str | None:
  from openpilot.apex.web.drive_retention import segment_route as route
  return route(name)


def is_uploaded(path: str) -> bool:
  try:
    return os.getxattr(path, MARK, follow_symlinks=False) == b"1"
  except OSError:
    return False  # unreadable counts as not uploaded, so nothing is deleted early on its strength


def mark_uploaded(path: str) -> None:
  os.setxattr(path, MARK, b"1", follow_symlinks=False)


def segment_files(path: str, video: bool = False) -> list[str]:
  found = []
  for name in LOG_FILES + (VIDEO_FILES if video else ()):
    p = os.path.join(path, name)
    try:
      st = os.lstat(p)
    except OSError:
      continue
    if os.path.isfile(p) and not os.path.islink(p) and 0 < st.st_size <= MAX_FILE:
      found.append(name)
  return found


def pending_segments(root: str, video: bool = False, now: float | None = None) -> list[tuple[str, int, str]]:
  """Oldest first (route, segment, path) for closed segments not uploaded yet."""
  now = time.time() if now is None else now
  out = []
  try:
    names = os.listdir(root)
  except OSError:
    return out
  for name in names:
    route = segment_route(name)
    path = os.path.join(root, name)
    if route is None or os.path.islink(path) or not os.path.isdir(path) or is_uploaded(path):
      continue
    try:
      if any(n.endswith(".lock") for n in os.listdir(path)):
        continue
      files = segment_files(path, video)
      if not files:
        continue
      newest = max([os.stat(path).st_mtime] + [os.stat(os.path.join(path, f)).st_mtime for f in files])
    except OSError:
      continue
    if now - newest >= QUIET_S:
      out.append((route, int(name.rpartition("--")[2]), path))
  out.sort(key=lambda t: (os.stat(t[2]).st_mtime if os.path.exists(t[2]) else 0.0, t[0], t[1]))
  return out


def awaiting_upload(root: str, dirs, routes, now: float | None = None) -> set[str]:
  """Routes in `routes` with a recent segment not uploaded yet: the deleter's 7-day expiry skips them."""
  if not routes or not linked():
    return set()
  cutoff = (time.time() if now is None else now) - GRACE_DAYS * 86400
  held: set[str] = set()
  for name in dirs:
    route = segment_route(name)
    if route in routes and route not in held:
      path = os.path.join(root, name)
      try:
        if os.stat(path).st_mtime > cutoff and not is_uploaded(path):
          held.add(route)
      except OSError:
        held.add(route)
  return held


# --- upload ---

def describe_file(path: str, size: int) -> dict:
  parts, whole, left = [], hashlib.sha256(), size
  with open(path, "rb") as f:
    while left > 0:
      data = f.read(min(PART, left))
      if not data:
        raise RuntimeError("segment file shrank while hashing")
      left -= len(data)
      whole.update(data)
      parts.append({"size": len(data), "sha256": hashlib.sha256(data).hexdigest()})
  return {"size": size, "sha256": whole.hexdigest(), "parts": parts}


def build_manifest(route: str, segment: int, path: str, identity: dict, video: bool = False) -> dict | None:
  artifacts = []
  for name in segment_files(path, video):
    size = os.stat(os.path.join(path, name)).st_size
    artifacts.append({"name": name, **describe_file(os.path.join(path, name), size)})
  if not artifacts:
    return None
  return {"route": route, "segment": segment, "created_at": os.stat(path).st_mtime, "commit": identity.get("commit", ""),
          "branch": identity.get("branch", ""), "version": identity.get("version", ""), "dirty": bool(identity.get("dirty")),
          "artifacts": artifacts}


def upload_segment(route: str, segment: int, path: str, config: dict, identity: dict, allowed=lambda: True,
                   video: bool = False, session=None) -> bool:
  """True once the Worker acknowledged the whole segment and it is marked."""
  endpoint = str(config.get("endpoint", ""))
  if not endpoint.startswith("https://") or not config.get("token"):
    raise ValueError("drive upload is not linked")
  if not allowed():
    return False
  manifest = build_manifest(route, segment, path, identity, video)
  if manifest is None:
    return False
  base = f"{endpoint.rstrip('/')}/segments/{quote(route, safe='')}/{segment}"
  own = session is None
  if own:
    import requests
    session = requests.Session()
  try:
    session.headers["Authorization"] = "Bearer " + config["token"]

    def send(method, url, **kwargs):
      if not allowed():
        raise RuntimeError("paused: the car is on or Wi-Fi is gone")
      r = session.request(method, url, timeout=TIMEOUT, allow_redirects=False, **kwargs)
      if r.status_code == 409 and url == base:
        raise Conflict()
      r.raise_for_status()
      if not r.json().get("ok"):
        raise RuntimeError("the Worker did not acknowledge the upload")

    try:
      send("PUT", base, json=manifest)
    except Conflict:
      mark_uploaded(path)  # a complete copy is already there: never loop on it
      return True
    for artifact in manifest["artifacts"]:
      with open(os.path.join(path, artifact["name"]), "rb") as f:
        for i, part in enumerate(artifact["parts"]):
          data = f.read(part["size"])
          if len(data) != part["size"] or hashlib.sha256(data).hexdigest() != part["sha256"]:
            raise RuntimeError("segment changed since it was hashed")
          send("PUT", f"{base}/files/{artifact['name']}/{i}", data=data)
    send("POST", base + "/complete")
  finally:
    if own:
      session.close()
  mark_uploaded(path)
  return True


# --- daemon ---

class UploadGate:
  """Car off, on Wi-Fi, and not metered unless allowed. Any error reads as no."""

  def __init__(self, hardware=None, clock=time.monotonic, offroad=None):
    self.hardware, self.clock = hardware, clock
    self.offroad = offroad or (lambda: OFFROAD_PARAM.read_text(encoding="utf-8").strip() == "1")
    self.allow_metered = False
    self.allowed, self.next_check = False, 0.0

  def __call__(self) -> bool:
    now = self.clock()
    if now >= self.next_check:
      self.next_check = now + GATE_S
      try:
        from openpilot.cereal import log
        nt = self.hardware.get_network_type()
        self.allowed = bool(self.offroad() and nt == log.DeviceState.NetworkType.wifi and
                            (self.allow_metered or not self.hardware.get_network_metered(nt)))
      except Exception:
        self.allowed = False
    return self.allowed


def identity(repo: Path) -> dict:
  def git(*args):
    try:
      return subprocess.check_output(["git", "-c", f"safe.directory={repo}", "-C", str(repo), *args],
                                     timeout=3, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL).decode().strip()
    except (OSError, subprocess.SubprocessError):
      return ""
  from openpilot.apex import APEX_VERSION
  return {"commit": git("rev-parse", "HEAD"), "branch": git("branch", "--show-current"), "version": APEX_VERSION,
          "dirty": bool(git("status", "--porcelain", "--untracked-files=no"))}


class Uploader:
  def __init__(self, root: str, gate, ident: dict, clock=time.monotonic, upload=upload_segment,
               config_paths=CONFIG_PATHS, status_path: Path = STATUS_PATH, settings=None):
    self.root, self.gate, self.ident, self.clock, self.upload = root, gate, ident, clock, upload
    self.config_paths, self.status_path = config_paths, status_path
    self.settings = settings or (lambda: __import__("openpilot.apex", fromlist=["load_config"]).load_config())
    self.failures: dict[str, int] = {}
    self.skip_until: dict[str, float] = {}
    self.uploaded = self.bytes = 0
    self.error = ""
    self.retry_at = 0.0

  def step(self) -> float:
    """One segment at most; returns seconds to wait before the next call."""
    config = read_config(self.config_paths)
    if not config:
      self._status(linked=False, pending=0)
      return IDLE_S
    settings = self.settings()
    video = bool(settings.get("drive_upload_video", False))
    if hasattr(self.gate, "allow_metered"):
      self.gate.allow_metered = bool(settings.get("drive_upload_metered", False))
    now = self.clock()
    if now < self.retry_at or not self.gate():
      self._status(linked=True, pending=None)
      return IDLE_S
    todo = [t for t in pending_segments(self.root, video) if self.skip_until.get(t[2], 0.0) <= now]
    self._status(linked=True, pending=len(todo))
    if not todo:
      return IDLE_S
    route, segment, path = todo[0]
    try:
      size = sum(os.stat(os.path.join(path, n)).st_size for n in segment_files(path, video))
      if self.upload(route, segment, path, config, self.ident, allowed=self.gate, video=video):
        self.uploaded += 1
        self.bytes += size
        self.failures.pop(path, None)
        self.error = ""
        return 0.0
    except Exception as e:
      self.error = type(e).__name__  # never the token or a response body
      self.failures[path] = self.failures.get(path, 0) + 1
      if self.failures[path] >= MAX_FAILURES:
        self.skip_until[path] = now + SKIP_S
        self.failures.pop(path)
      self.retry_at = now + RETRY_S
    return IDLE_S

  def _status(self, linked: bool, pending: int | None) -> None:
    try:
      tmp = Path(f"{self.status_path}.{os.getpid()}.tmp")
      tmp.write_text(json.dumps({"linked": linked, "pending": pending, "uploaded": self.uploaded,
                                 "bytes": self.bytes, "error": self.error, "ts": time.time()}), encoding="utf-8")
      os.replace(tmp, self.status_path)
    except OSError:
      pass


def read_status(path: Path = STATUS_PATH) -> dict:
  try:
    d = json.loads(path.read_text(encoding="utf-8"))
    return d if isinstance(d, dict) else {}
  except (OSError, ValueError):
    return {}


def main() -> None:
  from openpilot.common.hardware import HARDWARE
  from openpilot.common.hardware.hw import Paths
  from openpilot.common.realtime import set_core_affinity
  from openpilot.common.swaglog import cloudlog

  try:
    os.nice(19)
  except OSError:
    pass
  try:
    set_core_affinity([0, 1, 2, 3])
  except OSError as e:
    if e.errno != errno.EINVAL:
      cloudlog.exception("apex drive upload: core affinity unavailable")
  up = Uploader(Paths.log_root(), UploadGate(HARDWARE), identity(Path(__file__).resolve().parents[2]))
  while True:
    try:
      wait = up.step()
    except Exception:
      cloudlog.exception("apex drive upload step failed")
      wait = RETRY_S
    time.sleep(wait)


if __name__ == "__main__":
  main()
