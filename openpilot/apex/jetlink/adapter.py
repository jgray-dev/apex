"""Apex adapter to jetlink.openpilot (API 4) over stock Openpilot 1.0.

Zero params_keys.h edits: Jetlink's own keys live in /data/apex/jetlink/ (with
JetlinkMode and JetlinkChargePhone reading defaults from /data/apex/config.json),
while IsOffroad continues to read standard Openpilot Params.
"""
from __future__ import annotations

import functools
import json
import os
from pathlib import Path

from openpilot.apex import CONFIG_DIR, load_config

API = 4
UNSUPPORTED = "Jetlink requires a comma 3, comma 3X or comma 4"
JETLINK_STATE_DIR = CONFIG_DIR / "jetlink"
_MODE_MAP = {"off": "0", "0": "0", "usb": "1", "1": "1", "ios": "2", "2": "2"}
_APEX_KEYS = frozenset({"JetlinkMode", "JetlinkProgress", "JetlinkSpec", "JetlinkModel", "JetlinkChargePhone"})
_JSON_KEYS = frozenset({"JetlinkProgress", "JetlinkSpec", "JetlinkModel"})


def ensure_jetlink_dir(real_params_dir: Path | None = None) -> Path:
  """Sync Jetlink config keys & symlink IsOffroad into JETLINK_STATE_DIR.

  Respects both direct writes to JetlinkMode/JetlinkChargePhone AND later edits to
  /data/apex/config.json (syncing from config.json when missing or when config.json is newer).
  """
  from openpilot.apex import CONFIG_PATH
  JETLINK_STATE_DIR.mkdir(parents=True, exist_ok=True)
  cfg = load_config()
  try:
    cfg_mtime = CONFIG_PATH.stat().st_mtime_ns
  except OSError:
    cfg_mtime = 0

  for fname, want in (
    ("JetlinkMode", _MODE_MAP.get(str(cfg.get("jetlink_mode", "usb")).lower(), "1")),
    ("JetlinkChargePhone", "1" if cfg.get("jetlink_charge_phone", False) else "0"),
  ):
    fpath = JETLINK_STATE_DIR / fname
    try:
      st = fpath.stat()
      cur = fpath.read_text(encoding="utf-8").strip()
      need_write = (cfg_mtime > st.st_mtime_ns) and (cur != want)
    except OSError:
      need_write = True
    if need_write:
      tmp = fpath.with_suffix(".tmp")
      tmp.write_text(want, encoding="utf-8")
      os.replace(tmp, fpath)

  if real_params_dir is not None:
    offroad_link = JETLINK_STATE_DIR / "IsOffroad"
    target = real_params_dir / "IsOffroad"
    try:
      if offroad_link.is_symlink():
        if os.readlink(offroad_link) != str(target):
          offroad_link.unlink()
          offroad_link.symlink_to(target)
      elif not offroad_link.exists():
        offroad_link.symlink_to(target)
    except OSError:
      pass
  return JETLINK_STATE_DIR


def _read_apex_key(key: str):
  if key == "JetlinkMode":
    cfg = load_config()
    if "jetlink_mode" in cfg and not (JETLINK_STATE_DIR / ".override_mode").exists():
      want = _MODE_MAP.get(str(cfg.get("jetlink_mode", "usb")).lower(), "1")
      # Keep file in sync if present & config changed
      path = JETLINK_STATE_DIR / key
      if not path.exists():
        return want
  path = JETLINK_STATE_DIR / key
  try:
    text = path.read_text(encoding="utf-8")
    if key in _JSON_KEYS:
      try:
        return json.loads(text)
      except ValueError:
        return None
    return text
  except OSError:
    pass
  cfg = load_config()
  if key == "JetlinkMode":
    return _MODE_MAP.get(str(cfg.get("jetlink_mode", "usb")).lower(), "1")
  if key == "JetlinkChargePhone":
    return "1" if cfg.get("jetlink_charge_phone", False) else "0"
  return None


def _write_apex_key(key: str, value) -> None:
  JETLINK_STATE_DIR.mkdir(parents=True, exist_ok=True)
  path = JETLINK_STATE_DIR / key
  tmp = path.with_suffix(".tmp")
  if key in _JSON_KEYS or isinstance(value, (dict, list)):
    text = json.dumps(value)
  elif isinstance(value, bool):
    text = "1" if value else "0"
  elif isinstance(value, bytes):
    text = value.decode("utf-8", errors="replace")
  else:
    text = str(value)
  tmp.write_text(text, encoding="utf-8")
  os.replace(tmp, path)


def _remove_apex_key(key: str) -> None:
  try:
    (JETLINK_STATE_DIR / key).unlink()
  except OSError:
    pass


def supported_device(device_type=None) -> bool:
  if device_type is None:
    from openpilot.common.hardware import HARDWARE
    device_type = HARDWARE.get_device_type()
  return device_type in ("tici", "tizi", "mici")


def link_on() -> bool:
  """Fast stdlib check of whether Jetlink is enabled (respects live config.json changes)."""
  try:
    ensure_jetlink_dir()
  except OSError:
    pass
  val = _read_apex_key("JetlinkMode")
  return (val or "").strip() in ("1", "2")


@functools.cache
def _adapter_class():
  from jetlink.openpilot.interface import Keys
  from jetlink.openpilot.stock import Stock

  class ApexAdapter(Stock):
    ADAPTER_MODULE = "openpilot.apex.jetlink.adapter"
    KEYS = Keys(
      link="JetlinkMode",
      offroad="IsOffroad",
      progress="JetlinkProgress",
      spec="JetlinkSpec",
      big_model="JetlinkModel",
      charge_phone="JetlinkChargePhone",
    )
    IN_CONTROL_SERVICES = ("carState", "carControl", "selfdriveState")

    def params_dir(self) -> Path:
      return ensure_jetlink_dir(super().params_dir())

    def get(self, key: str):
      if key in _APEX_KEYS:
        return _read_apex_key(key)
      return super().get(key)

    def put(self, key: str, value, *, block: bool = False) -> None:
      if key in _APEX_KEYS:
        _write_apex_key(key, value)
        return
      super().put(key, value, block=block)

    def remove(self, key: str) -> None:
      if key in _APEX_KEYS:
        _remove_apex_key(key)
        return
      super().remove(key)

    def model_face(self):
      # modeld only: install ShadowUpgrade so big model swaps in mid-drive without disengaging
      cfg = load_config()
      if cfg.get("jetlink_auto_upgrade", True):
        from openpilot.apex.jetlink.upgrade import install
        install()
      return super().model_face()

    def small_reset(self, small):
      # OP 1.0's ModelState swaps its recurrent buffers with the outputs every frame, so after an odd number of frames
      # the stock reset zeroes the wrong half and a fallback starts from a stale history. Zero both
      try:
        queues = [q for name, nxt in small.state_pairs.items() for q in (small.input_queues[name], small.outputs[nxt])]
        packed = small.packed_input
      except (AttributeError, KeyError):
        return super().small_reset(small)
      from jetlink.openpilot.warp import reset_queues
      return reset_queues(queues, (packed,), getattr(small, "prev_desire", None))

    def engaged(self, sm) -> bool:
      if super().engaged(sm):
        return True
      # Also treat MADS lateral-only steering as in-control so shadow warmup runs before swap
      try:
        from openpilot.apex.mads import read_mads_state
        mads = read_mads_state()
        if mads.ts > 0.0 and (mads.lat_active or mads.active):
          return True
      except Exception:
        pass
      return False

  return ApexAdapter


def adapter():
  return _adapter_class()()


def owner_config():
  return _adapter_class().owner_config()


def main():
  _adapter_class().main()


def _cloudlog():
  from openpilot.common.swaglog import cloudlog
  return cloudlog


@functools.cache
def hooks():
  """Safe entrypoint every Apex hook calls (one per process, never raises)."""
  try:
    from jetlink.openpilot.hooks import Hooks, Off
  except Exception as e:
    return _NoJetlink(f"jetlink is missing: {e}")
  try:
    if not supported_device():
      return Off(UNSUPPORTED, link_on=link_on)
    return Hooks(API, adapter, link_on=link_on, log=_cloudlog)
  except Exception as e:
    return Off(str(e), link_on=link_on)


class _NoJetlink:
  def __init__(self, why: str):
    self._why = why

  def should_run(self, started, params, CP) -> bool:
    return False

  def status(self):
    return None

  def reason(self) -> str | None:
    return self._why if link_on() else None

  def prepare(self, chestnut: bool) -> bool:
    return False

  def attach(self, model, small, cam_w: int, cam_h: int):
    return model

  def handed_over(self, model) -> bool:
    return False

  def state(self, model) -> str:
    return "none"

  def shutdown_step(self, should_shutdown: bool, reason: str = "") -> bool:
    return should_shutdown

  def runtime(self):
    return None

  def swap_events(self, tick_s: float):
    return None
