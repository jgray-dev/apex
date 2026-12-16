"""Apex model viewer & Jetlink big-model picker helpers (used by comma 3X Settings UI & Web UI)."""
from __future__ import annotations

from typing import Any

from openpilot.apex.jetlink.adapter import _read_apex_key, _remove_apex_key, _write_apex_key, hooks

SMALL_MODEL_LABEL = "Scarab (OP 1.0 built-in)"
AUTO_OPTION = "Auto (Latest Default)"


def selected_big_model() -> dict[str, Any] | None:
  val = _read_apex_key("JetlinkModel")
  return val if isinstance(val, dict) else None


def active_model_label() -> str:
  sel = selected_big_model()
  if sel and sel.get("name"):
    return f"Big: {sel['name']}  |  Small: {SMALL_MODEL_LABEL}"
  return f"Small: {SMALL_MODEL_LABEL} (Big: Auto)"


def list_big_models(refresh: bool = False) -> list[dict[str, str]]:
  out: list[dict[str, str]] = []
  try:
    idx = hooks()._models.index(refresh=refresh)
    for m in getattr(idx, "models", ()) or ():
      out.append({
        "name": str(getattr(m, "name", "") or getattr(m, "ref", "")),
        "ref": str(getattr(m, "ref", "")),
        "sha256": str(getattr(m, "sha256", "")),
      })
  except Exception:
    pass
  return out


def select_big_model(name: str, refresh: bool = False) -> dict[str, Any]:
  if not name or name == AUTO_OPTION:
    _remove_apex_key("JetlinkModel")
    return {"ok": True, "selected": None, "label": active_model_label()}
  models = list_big_models(refresh=refresh)
  match = next((m for m in models if m["name"] == name or m["ref"] == name), None)
  if match is None and not refresh:
    models = list_big_models(refresh=True)
    match = next((m for m in models if m["name"] == name or m["ref"] == name), None)
  if match is None:
    return {"ok": False, "error": f"Model not found: {name}"}
  _write_apex_key("JetlinkModel", {"ref": match["ref"], "name": match["name"], "sha256": match["sha256"]})
  return {"ok": True, "selected": match, "label": active_model_label()}
