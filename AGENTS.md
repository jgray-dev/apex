# Apex 1.0 — Agent Guidelines & Lessons Learned

Read this before modifying code or shipping a release. Every item below comes from a real bug that hit the device.

## Pre-Ship Checklist (Mandatory Before Every Push)

1. **EVERYTHING is a new versioned branch (starting at `1.0.0`).**
   - The Web UI "Flash Branch" button flashes branches from `origin`. Never overwrite a previously shipped version branch — every new release/fix gets a new semver branch (`1.0.0`, `1.0.1`, `1.1.0`, etc., incremented as applicable for software) pushed to `origin`, alongside `main`.
   - This guarantees the user can always select any release in the Web UI or cleanly roll back to the previous version.
2. **Import-check every modified module, not just `py_compile`.**
   - *Incident (`4b49418` → `2434b79`):* Added `apex.QUIET_ALERTS` in `openpilot/selfdrive/selfdrived/events.py` without `import openpilot.apex as apex`. `py_compile` passed (valid syntax), unit tests passed (didn't import `events.py`), and `manager.py` crashed on import at boot (`NameError`), leaving the comma 3X stuck on the boot logo with `:8888` unreachable.
   - *Rule:* Never rely on `py_compile` alone. Before pushing, actually import `openpilot.system.manager.manager`, `openpilot.selfdrive.selfdrived.events`, and every modified Python module (using the repo's `uv`/venv Python), or run a linter (`ruff`/`pyflakes`) that catches undefined names (`F821`).
3. **Run `./scripts/apex-verify`** and confirm 0 failures and `prebuilt` intact.
4. **Never break zero-compile (`prebuilt`).**
   - Do not edit `cereal/*.capnp`, `common/params_keys.h`, or C++ files that require on-device SCons builds.
   - Keep `prebuilt` present in the repo root.
5. **Verify Raylib API names against the pinned wheel.**
   - *Incident:* `rl.draw_triangle` does not exist in `raylib_nb` (only `draw_triangle_fan` / `draw_triangle_strip`). Mocking it in tests hid the bug until an audit checked the real wheel.

## Hardware & Panda Rules (User's Comma 3X / 2021 Kia K5)

1. **NEVER run `PandaDFU.recover()` or `Panda.recover()` on this comma 3X.**
   - Hardware GPIO reset/BOOT0 into ST ROM DFU does not trigger on this unit, and the internal Panda bootstub speaks the **legacy SPI protocol**.
   - Flashing Panda app firmware must go through `panda/python/legacy_spi.py` (`migrate_legacy_tres_firmware`) when the new bootstub protocol doesn't answer.
   - Always keep `panda/python/legacy_spi.py` and the fallback in `openpilot/selfdrive/pandad/pandad.py` committed.
2. **Panda + Python MADS state must never diverge.**
   - With Alpha Longitudinal enabled, Panda does not read the K5 LFA button (`0x391`) — it only latches lateral permission on Main or SET/RES. Python (`openpilot/apex/mads.py`) must not arm lateral via LFA until Panda has latched (`_panda_lat`), or Panda will silently block `LKAS11` and trigger `steerTempUnavailable`.
   - `controlsd` must never write back to `/dev/shm/apex_mads` (that defeats the 0.5 s staleness check if `selfdrived` dies).

## Deployment & Web UI Rules

1. **Git commands run from the Web UI must never prompt for credentials.**
   - Always set `GIT_TERMINAL_PROMPT=0` and `stdin=subprocess.DEVNULL` for `git fetch` / `git ls-remote` in `openpilot/apex/web/webserver.py`.
2. **Guard dangerous actions with `IsOffroad == 1`.**
   - `IsOnroad` does not exist in `params_keys.h` — always check `IsOffroad == "1"` and fail closed.
3. **On-device model picker is exclusively for on-device small models.**
   - Jetlink big models are selected from the user's phone, not the comma UI or Web UI.
