"""Apex on-device small driving model viewer & picker (comma 3X Settings UI + Web UI).

Exclusively manages on-device small models (Scarab built-in + any OP 1.0-compatible
tinygrad .pkl models placed in /data/apex/models/). Jetlink big models are selected
from the phone app.
"""
from __future__ import annotations

from pathlib import Path
from typing import Any

from openpilot.apex import CONFIG_DIR, load_config, save_config

BUILTIN_MODEL_NAME = "Scarab (OP 1.0 built-in)"
SMALL_MODELS_DIR = CONFIG_DIR / "models"


def list_small_models() -> list[dict[str, str]]:
  """Return built-in Scarab plus any OP 1.0 tinygrad .pkl models in /data/apex/models/."""
  models: list[dict[str, str]] = [{"name": BUILTIN_MODEL_NAME, "path": ""}]
  try:
    if SMALL_MODELS_DIR.is_dir():
      for entry in sorted(SMALL_MODELS_DIR.iterdir()):
        if entry.is_file() and entry.suffix == ".pkl":
          models.append({"name": entry.stem, "path": str(entry)})
        elif entry.is_dir():
          pkl = entry / "driving_tinygrad.pkl"
          if pkl.is_file():
            models.append({"name": entry.name, "path": str(pkl)})
  except OSError:
    pass
  return models


def selected_small_model() -> str:
  name = str(load_config().get("small_model", "") or "").strip()
  if not name:
    return BUILTIN_MODEL_NAME
  valid = {m["name"] for m in list_small_models()}
  return name if name in valid else BUILTIN_MODEL_NAME


def resolve_small_model_path(default_path: Path) -> Path:
  """Return the selected on-device small model .pkl path, falling back safely to built-in Scarab."""
  sel = selected_small_model()
  if sel == BUILTIN_MODEL_NAME:
    return default_path
  for m in list_small_models():
    if m["name"] == sel and m["path"]:
      p = Path(m["path"])
      if p.is_file():
        return p
  return default_path


def reject_small_model(error: str) -> None:
  """modeld couldn't run the selected model: go back to the built-in one and keep the reason for the UI."""
  save_config({"small_model": "", "small_model_error": f"{selected_small_model()}: {error}"[:300]})


def small_model_error() -> str:
  return str(load_config().get("small_model_error", "") or "")


def select_small_model(name: str) -> dict[str, Any]:
  name = (name or "").strip() or BUILTIN_MODEL_NAME
  models = list_small_models()
  match = next((m for m in models if m["name"] == name), None)
  if match is None:
    return {"ok": False, "error": f"Small model not found: {name}"}
  save_config({"small_model": match["name"], "small_model_error": ""})
  return {"ok": True, "selected": match["name"], "models": models}
