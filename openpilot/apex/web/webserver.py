#!/usr/bin/env python3
"""Apex Web Dashboard — 100% Python stdlib asyncio HTTP + RFC 6455 WebSocket server on :8888.

Zero third-party web framework dependencies (works natively on Openpilot 1.0 / AGNOS 20.8).
Features:
  - Overview: Apex version/branch, storage usage, branch flasher, update maps, restart/reboot, Apex settings
  - Drives: HLS playback of qcamera.ts, 1 Hz telemetry scrub ribbon, Save/Unsave, streamed .tar download, Delete
  - Terminal: PTY-backed /bin/bash --login over WebSocket /ws (xterm.js compatible)
  - Verify: One-tap Apex diagnostics & hook integrity report
"""
from __future__ import annotations

import asyncio
import base64
import concurrent.futures
import fcntl
import hashlib
import json
import mimetypes
import os
import pty
import re
import shlex
import shutil
import struct
import subprocess
import termios
import time
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

from openpilot.apex import APEX_VERSION, CONFIG_DIR, load_config, save_config
from openpilot.apex.web import drive_download, drive_index, drive_retention

PORT = int(os.environ.get("APEX_WEB_PORT", "8888"))
REPO_DIR = Path(__file__).resolve().parents[3]
WEB_DIR = Path(__file__).resolve().parent
DATA_ROOT = os.environ.get("APEX_MEDIA_ROOT", "/data/media/0/realdata")
BRANCH_RE = re.compile(r"^[A-Za-z0-9._/-]{1,80}$")
WS_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

_WORKER = concurrent.futures.ThreadPoolExecutor(max_workers=2, thread_name_prefix="apex-web")


def _run_git(args: list[str], timeout: float = 30.0) -> tuple[int, str]:
  try:
    env = dict(os.environ)
    env["GIT_TERMINAL_PROMPT"] = "0"
    p = subprocess.run(
      ["git", "-C", str(REPO_DIR), *args],
      capture_output=True, text=True, timeout=timeout,
      stdin=subprocess.DEVNULL, env=env,
    )
    return p.returncode, (p.stdout + p.stderr).strip()
  except Exception as e:
    return 1, str(e)


_version_cache: dict | None = None


def _version_info() -> dict:
  # git status walks the whole tree, most of a core for a second: once per start is plenty while driving
  global _version_cache
  if _version_cache is not None and not _is_offroad():
    return _version_cache
  _, branch = _run_git(["rev-parse", "--abbrev-ref", "HEAD"], timeout=5.0)
  _, sha = _run_git(["rev-parse", "--short", "HEAD"], timeout=5.0)
  _, dirty = _run_git(["status", "--porcelain"], timeout=5.0)
  ver = f"Apex {APEX_VERSION}"
  _version_cache = {
    "version": ver,
    "expected": ver,
    "branch": branch or "main",
    "commit": sha or "unknown",
    "dirty": bool(dirty),
  }
  return _version_cache


def _storage_info() -> dict:
  stats = drive_index.storage_stats(DATA_ROOT)
  routes = drive_index.scan_routes(DATA_ROOT)
  drives_bytes = sum(int(r.get("bytes", 0)) for r in routes)
  saved_bytes = sum(int(r.get("bytes", 0)) for r in routes if r.get("saved"))
  return {
    "total": stats.get("total", 0),
    "used": stats.get("used", 0),
    "free": stats.get("free", 0),
    "drives": drives_bytes,
    "saved_bytes": saved_bytes,
    "retention_days": drive_retention.RETENTION_DAYS,
    "cleanup_interval": int(drive_retention.CLEANUP_INTERVAL),
  }


def _is_offroad() -> bool:
  """Fail closed: only allow flash/reboot/restart when IsOffroad == '1'."""
  if os.environ.get("APEX_TEST_OFFROAD") == "1":
    return True
  try:
    return Path("/data/params/d/IsOffroad").read_text(encoding="utf-8").strip() == "1"
  except OSError:
    return False


def _is_parked() -> bool:
  """Ignition on, but in Park and standing still. selfdrived says so every 50 ms, anything older than 0.5 s doesn't count."""
  try:
    from openpilot.apex.mads import read_mads_state
    return read_mads_state().parked
  except Exception:
    return False


def _safe_to_stop() -> bool:
  """Openpilot may go down: the car is off, or in Park. Turning it off can't be required, that can take the comma down too."""
  return _is_offroad() or _is_parked()


NOT_PARKED = "Shift into Park first. The engine can stay on."


def _version_key(name: str) -> tuple:
  """main first, then versions newest first, then the rest by name."""
  if name == "main":
    return 0, (), name
  if re.fullmatch(r"\d+(\.\d+)+", name):
    return 1, tuple(-int(n) for n in name.split(".")), name
  return 2, (), name


def _same_origin(headers: dict[str, str]) -> bool:
  """Reject cross-origin browser requests (blocks CSRF / cross-site WebSocket hijacking)."""
  origin = headers.get("origin", "").strip()
  if not origin:
    return True
  host = headers.get("host", "").strip().lower()
  if not host:
    return False
  try:
    parsed = urlparse(origin)
    return parsed.scheme in ("http", "https") and parsed.netloc.lower() == host
  except Exception:
    return False


APEX_REPO_URL = "https://github.com/jgray-dev/apex.git"


def _list_branches() -> dict:
  # Fast non-blocking ls-remote against jgray-dev/apex (downloads zero objects, ~0.5s on cellular)
  rc_ls, ls_out = _run_git(["ls-remote", "--heads", APEX_REPO_URL], timeout=10.0)
  remote_names: list[str] = []
  if rc_ls == 0:
    for line in ls_out.splitlines():
      parts = line.split()
      if len(parts) >= 2 and parts[1].startswith("refs/heads/"):
        remote_names.append(parts[1].removeprefix("refs/heads/"))

  # Grab local commit dates/subjects if we have refs cached
  meta: dict[str, tuple[str, str]] = {}
  rc, out = _run_git([
    "for-each-ref",
    "--sort=-committerdate",
    "--format=%(refname:short)|%(committerdate:iso-strict)|%(subject)",
    "refs/remotes/origin",
    "refs/heads",
  ], timeout=5.0)
  if rc == 0:
    for line in out.splitlines():
      parts = line.split("|", 2)
      ref = parts[0] if parts else ""
      if not ref or ref == "origin" or ref.endswith("/HEAD"):
        continue
      name = ref.removeprefix("origin/")
      if name and name != "HEAD" and name not in meta:
        meta[name] = (parts[1] if len(parts) > 1 else "", parts[2] if len(parts) > 2 else "")

  names = remote_names if remote_names else list(meta.keys())
  names = sorted(set(names), key=_version_key)
  branches = [
    {"name": n, "date": meta.get(n, ("", ""))[0], "subject": meta.get(n, ("", ""))[1]}
    for n in names
  ]
  _, cur = _run_git(["rev-parse", "--abbrev-ref", "HEAD"], timeout=5.0)
  return {"current": cur or "main", "branches": branches}


def _flash_branch(branch: str) -> tuple[int, dict]:
  if not _safe_to_stop():
    return 409, {"ok": False, "error": NOT_PARKED}
  if not branch or not BRANCH_RE.fullmatch(branch) or ".." in branch or branch.startswith("-"):
    return 400, {"ok": False, "error": "Invalid branch name"}
  _run_git(["remote", "set-url", "origin", APEX_REPO_URL], timeout=5.0)
  rc, out = _run_git(["fetch", "--depth=1", "origin", f"+refs/heads/{branch}:refs/remotes/origin/{branch}"], timeout=600.0)
  if rc != 0:
    return 500, {"ok": False, "error": f"git fetch failed: {out}"}
  rc_pre, pre_out = _run_git(["ls-tree", "--name-only", f"origin/{branch}", "prebuilt"], timeout=10.0)
  if rc_pre != 0 or "prebuilt" not in pre_out.splitlines():
    return 400, {"ok": False, "error": f"Branch '{branch}' is missing the prebuilt marker (refusing to trigger on-device compile)"}
  if not _safe_to_stop():
    return 409, {"ok": False, "error": "The car left Park during the download. Nothing was changed."}
  rc, out = _run_git(["checkout", "-f", "-B", branch, f"origin/{branch}"], timeout=120.0)
  if rc != 0:
    return 500, {"ok": False, "error": f"git checkout failed: {out}"}
  rc, out = _run_git(["reset", "--hard", f"origin/{branch}"], timeout=120.0)
  if rc != 0:
    return 500, {"ok": False, "error": f"git reset failed: {out}"}
  # Wipe safe_staging so updater never reverts on reboot
  try:
    if os.path.isdir("/data/safe_staging"):
      shutil.rmtree("/data/safe_staging", ignore_errors=True)
  except Exception:
    pass
  if not _safe_to_stop():
    return 409, {"ok": False, "error": f"{branch} is installed, but the car left Park. Reboot the device when you're parked."}
  subprocess.Popen(["bash", "-c", "sync; sleep 2; sudo reboot"])
  return 200, {"ok": True, "message": f"Flashed {branch}; rebooting..."}


def _run_diagnostics() -> dict:
  checks = []
  ver = _version_info()
  checks.append({
    "name": "Apex Version",
    "level": "ok",
    "cmd": "git rev-parse HEAD",
    "output": f"{ver['version']} ({ver['branch']} @ {ver['commit']})",
  })

  hook_targets = [
    ("card.py seatbelt & MADS", "openpilot/selfdrive/car/card.py", "ALT_EXP_MADS"),
    ("car_events.py seatbelt/ESC", "openpilot/selfdrive/car/car_events.py", "IGNORE_ESC"),
    ("dmonitoringd.py DM stub", "openpilot/selfdrive/monitoring/dmonitoringd.py", "DRIVER_MONITORING_OFF"),
    ("controlsd.py lateral & BrakeAssist", "openpilot/selfdrive/controls/controlsd.py", "apex_brake"),
    ("latcontrol_torque.py filters", "openpilot/selfdrive/controls/lib/latcontrol_torque.py", "_eps_governor"),
    ("long_mpc.py follow times", "openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py", "ENFORCE_FOLLOW"),
    ("cruise.py SET+2 & SLA", "openpilot/selfdrive/car/cruise.py", "ENGAGEMENT_OFFSET_KPH"),
    ("modeld.py Jetlink", "openpilot/selfdrive/modeld/modeld.py", "jetlink_model"),
    ("values.py K5 MANDO_RADAR", "opendbc_repo/opendbc/car/hyundai/values.py", "MANDO_RADAR"),
    ("carcontroller.py chime fix", "opendbc_repo/opendbc/car/hyundai/carcontroller.py", "not CS.out.brakePressed"),
    ("augmented_road_view.py HUD", "openpilot/selfdrive/ui/onroad/augmented_road_view.py", "_apex_edge_glow"),
    ("alert_renderer.py quiet alerts", "openpilot/selfdrive/ui/onroad/alert_renderer.py", "is_quiet_alert"),
    ("prebuilt marker", "prebuilt", None),
    ("MADS Panda firmware", "panda/board/obj/panda_h7.bin.signed", None),
  ]
  for label, rel, marker in hook_targets:
    p = REPO_DIR / rel
    if not p.exists():
      checks.append({"name": label, "level": "fail", "cmd": f"test -e {rel}", "output": f"missing {rel}"})
    elif marker is None:
      checks.append({"name": label, "level": "ok", "cmd": f"stat {rel}", "output": f"present ({p.stat().st_size} bytes)"})
    else:
      txt = p.read_text(encoding="utf-8", errors="ignore")
      ok = marker in txt
      checks.append({
        "name": label,
        "level": "ok" if ok else "fail",
        "cmd": f"grep {marker} {rel}",
        "output": "ok" if ok else f"marker {marker!r} missing",
      })

  passed = sum(1 for c in checks if c["level"] == "ok")
  return {
    "ok": passed == len(checks),
    "summary": f"{passed}/{len(checks)} checks passed",
    "checks": checks,
    "config": load_config(),
  }


def _http_status_line(code: int) -> str:
  reasons = {
    200: "OK", 204: "No Content", 206: "Partial Content",
    400: "Bad Request", 403: "Forbidden", 404: "Not Found",
    405: "Method Not Allowed", 409: "Conflict", 500: "Internal Server Error",
  }
  return f"HTTP/1.1 {code} {reasons.get(code, 'OK')}\r\n"


async def _send_bytes(writer: asyncio.StreamWriter, code: int, body: bytes, content_type: str = "application/octet-stream",
                      extra_headers: dict[str, str] | None = None) -> None:
  headers = [
    _http_status_line(code),
    f"Content-Type: {content_type}\r\n",
    f"Content-Length: {len(body)}\r\n",
    "Cache-Control: no-store\r\n",
    "Connection: close\r\n",
  ]
  if extra_headers:
    for k, v in extra_headers.items():
      headers.append(f"{k}: {v}\r\n")
  headers.append("\r\n")
  writer.write("".join(headers).encode("utf-8") + body)
  await writer.drain()


async def _send_json(writer: asyncio.StreamWriter, data: dict | list, code: int = 200) -> None:
  await _send_bytes(writer, code, json.dumps(data).encode("utf-8"), "application/json; charset=utf-8")


async def _send_file(writer: asyncio.StreamWriter, path: str, content_type: str | None = None) -> None:
  if not os.path.isfile(path):
    await _send_json(writer, {"error": "not found"}, 404)
    return
  size = os.path.getsize(path)
  ctype = content_type or mimetypes.guess_type(path)[0] or "application/octet-stream"
  hdr = (
    _http_status_line(200)
    + f"Content-Type: {ctype}\r\n"
    + f"Content-Length: {size}\r\n"
    + "Connection: close\r\n\r\n"
  )
  writer.write(hdr.encode("utf-8"))
  await writer.drain()
  with open(path, "rb") as f:
    while True:
      chunk = f.read(256 * 1024)
      if not chunk:
        break
      writer.write(chunk)
      await writer.drain()


# ── RFC 6455 WebSocket + PTY Bash Terminal (/ws) ───────────────────────────

def _ws_frame(payload: bytes, opcode: int = 1) -> bytes:
  n = len(payload)
  hdr = bytearray([0x80 | (opcode & 0x0F)])
  if n < 126:
    hdr.append(n)
  elif n < 65536:
    hdr.append(126)
    hdr.extend(struct.pack("!H", n))
  else:
    hdr.append(127)
    hdr.extend(struct.pack("!Q", n))
  return bytes(hdr) + payload


_WS_MAX_PAYLOAD = 1024 * 1024


async def _ws_read_message(reader: asyncio.StreamReader) -> tuple[int, bytes] | None:
  """Read one complete masked RFC 6455 client message (handles continuation frames & caps size)."""
  msg_opcode: int | None = None
  chunks: list[bytes] = []
  total = 0
  while True:
    try:
      hdr = await reader.readexactly(2)
    except (asyncio.IncompleteReadError, ConnectionError):
      return None
    fin = bool(hdr[0] & 0x80)
    opcode = hdr[0] & 0x0F
    masked = bool(hdr[1] & 0x80)
    length = hdr[1] & 0x7F
    if not masked:
      return None  # RFC 6455: client->server frames MUST be masked
    try:
      if length == 126:
        length = struct.unpack("!H", await reader.readexactly(2))[0]
      elif length == 127:
        length = struct.unpack("!Q", await reader.readexactly(8))[0]
      if length > _WS_MAX_PAYLOAD or total + length > _WS_MAX_PAYLOAD:
        return None
      mask = await reader.readexactly(4)
      data = bytearray(await reader.readexactly(length))
    except (asyncio.IncompleteReadError, ConnectionError):
      return None
    for i in range(length):
      data[i] ^= mask[i % 4]
    payload = bytes(data)
    if opcode >= 8:  # control frame (close/ping/pong) may interleave
      return opcode, payload
    if opcode != 0:
      msg_opcode = opcode
    elif msg_opcode is None:
      return None  # unexpected continuation frame
    chunks.append(payload)
    total += length
    if fin:
      return msg_opcode, b"".join(chunks)


def _write_all(fd: int, data: bytes) -> None:
  mv = memoryview(data)
  while mv:
    written = os.write(fd, mv)
    if written <= 0:
      break
    mv = mv[written:]


async def _handle_terminal_ws(reader: asyncio.StreamReader, writer: asyncio.StreamWriter, headers: dict[str, str]) -> None:
  if not _same_origin(headers):
    await _send_bytes(writer, 403, b"cross-origin websocket forbidden", "text/plain")
    return
  key = headers.get("sec-websocket-key", "").strip()
  if not key:
    await _send_bytes(writer, 400, b"missing websocket key", "text/plain")
    return
  accept = base64.b64encode(hashlib.sha1((key + WS_MAGIC).encode("ascii")).digest()).decode("ascii")
  resp = (
    "HTTP/1.1 101 Switching Protocols\r\n"
    "Upgrade: websocket\r\n"
    "Connection: Upgrade\r\n"
    f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
  )
  writer.write(resp.encode("ascii"))
  await writer.drain()

  pid, fd = pty.fork()
  if pid == 0:
    os.chdir(str(REPO_DIR))
    env = dict(os.environ)
    env["TERM"] = "xterm-256color"
    env.pop("VIRTUAL_ENV", None)
    os.execvpe("/bin/bash", ["/bin/bash", "--login"], env)

  os.set_blocking(fd, False)
  loop = asyncio.get_running_loop()
  out_q: asyncio.Queue[bytes | None] = asyncio.Queue()
  in_buf = bytearray()
  writer_registered = False
  pty_closed = asyncio.Event()
  reader_registered = True

  def _stop_pty_writer() -> None:
    nonlocal writer_registered
    if writer_registered:
      writer_registered = False
      try:
        loop.remove_writer(fd)
      except Exception:
        pass

  def _flush_pty_input() -> None:
    nonlocal writer_registered
    while in_buf:
      try:
        n = os.write(fd, in_buf)
        if n <= 0:
          break
        del in_buf[:n]
      except BlockingIOError:
        break
      except OSError:
        in_buf.clear()
        _stop_pty_writer()
        return
    if not in_buf:
      _stop_pty_writer()

  def _enqueue_pty_input(chunk: bytes) -> None:
    nonlocal writer_registered
    if not chunk:
      return
    in_buf.extend(chunk)
    _flush_pty_input()
    if in_buf and not writer_registered:
      writer_registered = True
      loop.add_writer(fd, _flush_pty_input)

  def _stop_pty_reader() -> None:
    nonlocal reader_registered
    if reader_registered:
      reader_registered = False
      try:
        loop.remove_reader(fd)
      except Exception:
        pass
      out_q.put_nowait(None)

  def _on_pty_read() -> None:
    try:
      data = os.read(fd, 4096)
      if data:
        out_q.put_nowait(data)
      else:
        _stop_pty_reader()
    except BlockingIOError:
      return
    except OSError:
      _stop_pty_reader()

  loop.add_reader(fd, _on_pty_read)

  async def _pty_to_ws() -> None:
    try:
      while True:
        chunk = await out_q.get()
        if chunk is None:
          break
        # Opcode 2 (binary) so split or non-UTF-8 PTY output never breaks WebSocket framing
        writer.write(_ws_frame(chunk, opcode=2))
        await writer.drain()
      writer.write(_ws_frame(b"", opcode=8))
      await writer.drain()
    except Exception:
      pass
    finally:
      pty_closed.set()

  pump = asyncio.create_task(_pty_to_ws())
  try:
    while not pty_closed.is_set():
      read_task = asyncio.create_task(_ws_read_message(reader))
      wait_pty = asyncio.create_task(pty_closed.wait())
      done, pending = await asyncio.wait({read_task, wait_pty}, return_when=asyncio.FIRST_COMPLETED)
      for p in pending:
        p.cancel()
      if pty_closed.is_set():
        break
      frame = read_task.result()
      if frame is None:
        break
      opcode, data = frame
      if opcode == 8:  # close
        try:
          writer.write(_ws_frame(b"", opcode=8))
          await writer.drain()
        except Exception:
          pass
        break
      if opcode == 9:  # ping -> pong
        writer.write(_ws_frame(data, opcode=10))
        await writer.drain()
        continue
      if opcode in (1, 2):
        # xterm.js resize control packet {"resize": [cols, rows]} or {"cols": .., "rows": ..}
        if data.startswith(b"{"):
          try:
            obj = json.loads(data.decode("utf-8"))
            if isinstance(obj, dict) and ("resize" in obj or ("cols" in obj and "rows" in obj)):
              cols, rows = obj["resize"] if "resize" in obj else (obj["cols"], obj["rows"])
              winsize = struct.pack("HHHH", int(rows), int(cols), 0, 0)
              fcntl.ioctl(fd, termios.TIOCSWINSZ, winsize)
              continue
          except Exception:
            pass
        _enqueue_pty_input(data)
  finally:
    _stop_pty_reader()
    _stop_pty_writer()
    pump.cancel()
    try:
      os.close(fd)
    except OSError:
      pass
    try:
      os.kill(pid, 9)
    except OSError:
      pass
    try:
      os.waitpid(pid, 0)
    except OSError:
      pass


# ── HTTP Router ────────────────────────────────────────────────────────────

async def _handle_client(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
  loop = asyncio.get_running_loop()
  try:
    req_line = await asyncio.wait_for(reader.readline(), timeout=15.0)
    if not req_line:
      return
    parts = req_line.decode("latin-1").strip().split()
    if len(parts) < 2:
      return
    method, raw_target = parts[0].upper(), parts[1]
    headers: dict[str, str] = {}
    while True:
      line = await asyncio.wait_for(reader.readline(), timeout=10.0)
      if not line or line in (b"\r\n", b"\n"):
        break
      if b":" in line:
        k, v = line.decode("latin-1").split(":", 1)
        headers[k.strip().lower()] = v.strip()

    parsed = urlparse(raw_target)
    path = unquote(parsed.path)
    qs = parse_qs(parsed.query)

    if path == "/ws" and headers.get("upgrade", "").lower() == "websocket":
      await _handle_terminal_ws(reader, writer, headers)
      return

    # Enforce same-origin + JSON content-type on state-changing browser requests (blocks CSRF)
    if method in ("POST", "PUT", "DELETE"):
      if not _same_origin(headers):
        await _send_json(writer, {"ok": False, "error": "cross-origin request forbidden"}, 403)
        return

    content_len = int(headers.get("content-length", "0") or "0")
    if content_len > 1024 * 1024:
      await _send_json(writer, {"ok": False, "error": "body too large"}, 400)
      return
    body = await asyncio.wait_for(reader.readexactly(content_len), timeout=15.0) if content_len > 0 else b""
    if method in ("POST", "PUT") and body and "application/json" not in headers.get("content-type", "").lower():
      await _send_json(writer, {"ok": False, "error": "Content-Type must be application/json"}, 400)
      return

    if path in ("/", "/index.html"):
      await _send_file(writer, str(WEB_DIR / "index.html"), "text/html; charset=utf-8")
      return

    if path == "/api/version" and method == "GET":
      await _send_json(writer, await loop.run_in_executor(_WORKER, _version_info))
      return

    if path == "/api/storage" and method == "GET":
      await _send_json(writer, await loop.run_in_executor(_WORKER, _storage_info))
      return

    if path == "/api/config":
      if method == "GET":
        await _send_json(writer, load_config())
      elif method == "POST":
        if not _safe_to_stop():
          await _send_json(writer, {"ok": False, "error": NOT_PARKED}, 409)
          return
        updates = json.loads(body.decode("utf-8") or "{}")
        if not isinstance(updates, dict):
          await _send_json(writer, {"error": "expected object"}, 400)
          return
        await _send_json(writer, save_config(updates))
      return

    if path == "/api/upload":
      from openpilot.apex import drive_upload
      if method == "GET":  # status only: the token never leaves the device
        st = drive_upload.read_status()
        await _send_json(writer, {"linked": drive_upload.linked(), "pending": st.get("pending"),
                                  "uploaded": st.get("uploaded", 0), "error": st.get("error", "")})
      elif method == "POST":
        data = json.loads(body.decode("utf-8") or "{}")
        try:
          drive_upload.save_config(str(data.get("endpoint", "")).strip(), str(data.get("token", "")).strip())
        except (ValueError, OSError) as e:
          await _send_json(writer, {"ok": False, "error": str(e)}, 400)
          return
        await _send_json(writer, {"ok": True})
      return

    if path == "/api/fallbacks" and method == "GET":  # apex features that turned themselves off in the last 24 h
      from openpilot.apex.fallback import read_fallbacks
      await _send_json(writer, {"fallbacks": read_fallbacks()})
      return

    if path == "/api/branches" and method == "GET":
      await _send_json(writer, await loop.run_in_executor(_WORKER, _list_branches))
      return

    if path == "/api/models":
      from openpilot.apex import models_ui
      if method == "GET":
        def _get_models():
          sel = models_ui.selected_small_model()
          return {"selected": sel, "models": models_ui.list_small_models(), "error": models_ui.small_model_error()}
        await _send_json(writer, await loop.run_in_executor(_WORKER, _get_models))
      elif method == "POST":
        if not _safe_to_stop():
          await _send_json(writer, {"ok": False, "error": NOT_PARKED}, 409)
          return
        data = json.loads(body.decode("utf-8") or "{}")
        res = await loop.run_in_executor(_WORKER, models_ui.select_small_model, str(data.get("name", "")))
        await _send_json(writer, res, 200 if res.get("ok") else 400)
      return

    if path == "/api/flash" and method == "POST":
      data = json.loads(body.decode("utf-8") or "{}")
      code, res = await loop.run_in_executor(_WORKER, _flash_branch, str(data.get("branch", "")))
      await _send_json(writer, res, code)
      return

    if path == "/api/diagnostics" and method == "POST":
      await _send_json(writer, await loop.run_in_executor(_WORKER, _run_diagnostics))
      return

    if path == "/api/feedback" and method == "GET":
      await _send_json(writer, {"reports": [], "enabled": False})
      return

    if path.startswith("/api/device/") and method == "POST":
      action = path.removeprefix("/api/device/")
      if action in ("reboot", "restart") and not _safe_to_stop():
        await _send_json(writer, {"ok": False, "error": NOT_PARKED}, 409)
        return
      if action == "reboot":
        subprocess.Popen(["bash", "-c", "sleep 1 && sudo reboot"])
        await _send_json(writer, {"ok": True, "message": "Rebooting device..."})
      elif action == "restart":
        subprocess.Popen(["bash", "-c", "sleep 1 && sudo systemctl restart comma"])  # killing tmux alone starts nothing again
        await _send_json(writer, {"ok": True, "message": "Restarting Apex..."})
      elif action == "maps":
        CONFIG_DIR.mkdir(parents=True, exist_ok=True)
        region = str(load_config().get("osm_state", "US"))
        (CONFIG_DIR / "osm_update_requested").write_text(region, encoding="utf-8")
        await _send_json(writer, {"ok": True, "message": f"OSM map update queued ({region})"})
      else:
        await _send_json(writer, {"ok": False, "message": f"Unknown action: {action}"}, 400)
      return

    # ── Drives Dashcam Viewer API (ported directly from Funnypilot 3.7.14) ─
    if path == "/api/drives" and method == "GET":
      def _load_drives():
        drives = drive_index.scan_routes(DATA_ROOT)
        drives_bytes = sum(int(d.get("bytes", 0)) for d in drives)
        saved_bytes = sum(int(d.get("bytes", 0)) for d in drives if d.get("saved"))
        stats = drive_index.storage_stats(DATA_ROOT)
        storage = {
          "total": stats.get("total", 0),
          "used": stats.get("used", 0),
          "free": stats.get("free", 0),
          "drives": drives_bytes,
          "saved_bytes": saved_bytes,
          "retention_days": drive_retention.RETENTION_DAYS,
          "cleanup_interval": int(drive_retention.CLEANUP_INTERVAL),
        }
        status = drive_index.realdata_status(DATA_ROOT)
        return {"drives": drives, "storage": storage, "status": status}
      await _send_json(writer, await loop.run_in_executor(_WORKER, _load_drives))
      return

    m = re.fullmatch(r"/api/drives/([^/]+)(?:/(.*))?", path)
    if m:
      route, sub = m.group(1), m.group(2) or ""
      if sub == "" and method == "GET":
        def _detail():
          segs = drive_index.route_segments(route, DATA_ROOT)
          if not segs:
            return None
          saved = route in drive_retention.read_saved(DATA_ROOT)
          has_qcam = any(os.path.isfile(os.path.join(drive_index.segment_path(route, s, DATA_ROOT) or "", "qcamera.ts")) for s in segs)
          has_fcam = any(os.path.isfile(os.path.join(drive_index.segment_path(route, s, DATA_ROOT) or "", "fcamera.hevc")) for s in segs)
          has_ecam = any(os.path.isfile(os.path.join(drive_index.segment_path(route, s, DATA_ROOT) or "", "ecamera.hevc")) for s in segs)
          cams = []
          if has_qcam:
            cams.append({"key": "qcamera", "file": "qcamera.ts", "label": "Road (Preview)", "playable": True})
          if has_fcam:
            cams.append({"key": "fcamera", "file": "fcamera.hevc", "label": "Road (Full HEVC)", "playable": False})
          if has_ecam:
            cams.append({"key": "ecamera", "file": "ecamera.hevc", "label": "Wide (Full HEVC)", "playable": False})
          return {"route": route, "saved": saved, "segments": segs, "cameras": cams}
        det = await loop.run_in_executor(_WORKER, _detail)
        if det is None:
          await _send_json(writer, {"error": "drive not found"}, 404)
        else:
          await _send_json(writer, det)
        return
      if sub == "" and method == "DELETE":
        try:
          removed, freed = await loop.run_in_executor(_WORKER, drive_index.delete_route, route, DATA_ROOT)
          await _send_json(writer, {"ok": True, "segments": removed, "bytes": freed, "removed": removed, "freed": freed})
        except drive_retention.SavedDriveError as e:
          await _send_json(writer, {"ok": False, "error": str(e)}, 409)
        except drive_retention.ActiveDriveError as e:
          await _send_json(writer, {"ok": False, "error": str(e)}, 409)
        except ValueError as e:
          await _send_json(writer, {"ok": False, "error": str(e)}, 400)
        return
      if sub == "saved" and method in ("POST", "PUT"):
        data = json.loads(body.decode("utf-8") or "{}")
        saved = bool(data.get("saved", True))
        try:
          res = await loop.run_in_executor(_WORKER, drive_index.set_route_saved, route, saved, DATA_ROOT)
          await _send_json(writer, {"ok": True, "route": route, "saved": res})
        except FileNotFoundError as e:
          await _send_json(writer, {"ok": False, "error": str(e)}, 404)
        except ValueError as e:
          await _send_json(writer, {"ok": False, "error": str(e)}, 400)
        return
      if sub == "hls.m3u8" and method == "GET":
        def _playlist():
          segs = drive_index.route_segments(route, DATA_ROOT)
          qsegs = [s for s in segs if os.path.isfile(os.path.join(drive_index.segment_path(route, s, DATA_ROOT) or "", "qcamera.ts"))]
          if not qsegs:
            return None
          return drive_index.hls_playlist(route, qsegs)
        playlist = await loop.run_in_executor(_WORKER, _playlist)
        if playlist is None:
          await _send_json(writer, {"error": "no video segments"}, 404)
        else:
          await _send_bytes(writer, 200, playlist.encode("utf-8"), "application/vnd.apple.mpegurl")
        return
      if sub == "timeline" and method == "GET":
        tl = await loop.run_in_executor(_WORKER, drive_index.route_timeline, route, DATA_ROOT, 8)
        await _send_json(writer, tl or {"rows": [], "marks": [], "pending": []})
        return
      if sub == "download" and method == "GET":
        what = (qs.get("what", ["video"])[0] or "video").lower()
        if what not in ("video", "data", "all"):
          await _send_json(writer, {"error": "invalid what parameter"}, 400)
          return
        segs = await loop.run_in_executor(_WORKER, drive_index.route_segments, route, DATA_ROOT)
        if not segs:
          await _send_json(writer, {"error": "not found"}, 404)
          return
        if what == "video":
          files = ("qcamera.ts", "fcamera.hevc", "ecamera.hevc")
        elif what == "data":
          files = ("qlog.zst", "rlog.zst", "qlog", "rlog")
        else:
          files = ("qcamera.ts", "fcamera.hevc", "ecamera.hevc", "qlog.zst", "rlog.zst")
        safe_route = re.sub(r"[^A-Za-z0-9._-]", "_", route)
        hdr = (
          _http_status_line(200)
          + "Content-Type: application/x-tar\r\n"
          + f'Content-Disposition: attachment; filename="{safe_route}-{what}.tar"\r\n'
          + "Transfer-Encoding: chunked\r\n"
          + "Connection: close\r\n\r\n"
        )
        writer.write(hdr.encode("utf-8"))
        await writer.drain()
        seg_path_fn = lambda r, s: drive_index.segment_path(r, s, DATA_ROOT)
        gen = drive_download.tar_chunks(route, segs, files, seg_path_fn)
        while True:
          chunk = await loop.run_in_executor(_WORKER, next, gen, None)
          if chunk is None:
            break
          writer.write(f"{len(chunk):x}\r\n".encode("ascii") + chunk + b"\r\n")
          await writer.drain()
        writer.write(b"0\r\n\r\n")
        await writer.drain()
        return
      seg_m = re.fullmatch(r"seg/(\d+)/([^/]+)", sub)
      if seg_m and method == "GET":
        seg_num = int(seg_m.group(1))
        fname = seg_m.group(2)
        if fname not in ("qcamera.ts", "fcamera.hevc", "ecamera.hevc", "qlog.zst", "rlog.zst"):
          await _send_json(writer, {"error": "forbidden file"}, 403)
          return
        seg_dir = drive_index.segment_path(route, seg_num, DATA_ROOT)
        if seg_dir is None:
          await _send_json(writer, {"error": "not found"}, 404)
          return
        await _send_file(writer, os.path.join(seg_dir, fname), "video/mp2t" if fname.endswith(".ts") else None)
        return

    await _send_json(writer, {"error": "not found"}, 404)
  except Exception as e:
    try:
      await _send_json(writer, {"error": str(e)}, 500)
    except Exception:
      pass
  finally:
    try:
      writer.close()
      await writer.wait_closed()
    except Exception:
      pass


async def run_server(host: str = "0.0.0.0", port: int = PORT) -> None:
  server = await asyncio.start_server(_handle_client, host, port, reuse_address=True)
  async with server:
    await server.serve_forever()


def main() -> None:
  try:
    os.nice(10)
  except OSError:
    pass
  asyncio.run(run_server())


if __name__ == "__main__":
  main()
