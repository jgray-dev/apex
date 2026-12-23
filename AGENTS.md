# Apex 1.0 — Agent Guidelines & Lessons Learned

Read this before modifying code or shipping a release. Every item below comes from a real bug that hit the device.

## Pre-Ship Checklist (Mandatory Before Every Push)

1. **EVERYTHING is a new versioned branch (starting at `1.0.0`).**
   - The Web UI "Flash Branch" button flashes branches from `origin`. Never overwrite a previously shipped version branch — every new release/fix gets a new semver branch (`1.0.0`, `1.0.1`, `1.1.0`, etc., incremented as applicable for software) pushed to `origin`, alongside `main`.
   - This guarantees the user can always select any release in the Web UI or cleanly roll back to the previous version.
2. **Import-check every modified module, not just `py_compile`.**
   - *Incident (`4b49418` → `2434b79`):* Added `apex.QUIET_ALERTS` in `openpilot/selfdrive/selfdrived/events.py` without `import openpilot.apex as apex`. `py_compile` passed (valid syntax), unit tests passed (didn't import `events.py`), and `manager.py` crashed on import at boot (`NameError`), leaving the comma 3X stuck on the boot logo with `:8888` unreachable.
   - *Rule:* Never rely on `py_compile` alone. Before pushing, actually import `openpilot.system.manager.manager`, `openpilot.selfdrive.selfdrived.events`, and every modified Python module (using the repo's `uv`/venv Python), or run a linter (`ruff`/`pyflakes`) that catches undefined names (`F821`).
3. **Run `./scripts/apex-verify`** and confirm 0 failures and `prebuilt` intact. Run it on the comma too (from a copy outside `/data/openpilot`): only there are the real imports checked.
   - *Incident (`1.1.7`):* the web test faked "onroad" but not Park, so on the parked comma `/api/device/reboot` really ran `sudo reboot` with the ignition on. A test must fake every input of `_safe_to_stop()` and mock `subprocess.Popen` around anything that reboots, restarts or flashes.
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
   - *Incident (first test drive of `1.0.0`):* Python armed steering on an LFA press that Panda never latched. Panda blocked every `LKAS11`, the EPS faulted, and the driver got "TAKE CONTROL".
   - *Rule:* every path that arms lateral in `openpilot/apex/mads.py` needs a matching latch in `opendbc_repo/opendbc/safety/modes/hyundai_common.h`, with a test on both sides (`test_hyundai_mads.py`, `test_apex.py`).
   - The LFA button is the only thing that turns steering on (since `1.0.3`). Cruise Main and engaging ACC must not. The panda may permit more than Python asks for, never less.
   - `/data/apex/config.json` keeps every old default, so changing `DEFAULT_CONFIG` does nothing on the device.
   - The LFA button is `0x391` bit 4. It is not on Panda's RX check list, so it is read in `rx_hook_copy` (`safety.h`), not in the normal RX hook.
   - `controlsd` must never write back to `/dev/shm/apex_mads` (that defeats the 0.5 s staleness check if `selfdrived` dies).
   - *Incident (`1.0.0`–`1.0.2`):* steering armed itself in Park, and the lateral-only path showed every event's alert, so the screen went red with "Gear not D". A condition that only pauses steering must be exempt from the alert too, not just from disarming (`MADS_*_EXEMPT` in `selfdrived.py`).
   - *Incident (`1.0.0`–`1.0.3`):* the dash icon was lit by `CC.enabled or CC.latActive`, so ACC alone showed the green steering icon while nothing steered. Anything that tells the driver the car is steering must come from `CC.latActive` only (`TestDashIcon`).
3. **After any change under `opendbc_repo/opendbc/safety/` (or `panda/board/`), rebuild the firmware with `scripts/apex-build-panda` and commit the result.** The device flashes the prebuilt binary, so a header change alone does nothing. `apex-verify` compares the source hash.
4. **Never toggle Alpha Longitudinal with the ignition on, and avoid restarting the comma with it on while it's enabled.** The K5 can latch a cruise fault until the car itself is restarted. With it off (stock ACC), restarting in Park with the engine on caused no fault.

5. **With the car off the comma stays up 16 h (`apex.OFFROAD_MAX_S`, `system/hardware/power_monitoring.py`); stock's car-battery charge estimate no longer powers it down, the 11.8 V low-voltage guard does.**
   - *Finding (12/19 logs):* on the user's K5 the comma's logs stop the instant the ignition goes off, with no `shutting device down` ever logged: the harness power itself drops with the car. Software can't keep it up then; it needs power that stays on with the car off. Check the swaglogs for that line (or `STATUS_PACKET` with `ignitionLine: False`) before blaming software for the device being offline.

## Deployment & Web UI Rules

1. **Git commands run from the Web UI must never prompt for credentials.**
   - Always set `GIT_TERMINAL_PROMPT=0` and `stdin=subprocess.DEVNULL` for `git fetch` / `git ls-remote` in `openpilot/apex/web/webserver.py`.
2. **Guard dangerous actions (flash, reboot, restart, settings) with `_safe_to_stop()` in `webserver.py`: `IsOffroad == "1"`, or in Park and standing still.**
   - *Incident (`1.0.0`–`1.0.5`):* only `IsOffroad` counted, so flashing needed the car off, and on the user's car that takes the comma down with it. The flash button could not be used at all.
   - Park comes from `selfdrived` through `/dev/shm/apex_mads` and expires after 0.5 s. No answer means no.
   - `IsOnroad` does not exist in `params_keys.h`.
3. **On-device model picker is exclusively for on-device small models.**
   - Jetlink big models are selected from the user's phone, not the comma UI or Web UI.

## Lane Change Rules

1. **Automatic lane changes (`openpilot/apex/lane_change.py`) need the car's blind spot sensors and a blinker that came on while steering.** Keep both conditions: without sensors the blind spot always reads clear, and a blinker that was already on is no request.
2. **`lane_change_min_mph` (45, since `1.1.11`; it replaced `blinker_min_speed_mph`, 60, which a device's config.json may still hold and nothing reads) decides what the blinker means:** below it steering pauses for a turn, above it the car changes lanes. One setting for both, so a lane change never runs into a pause halfway. Lowering it makes a signal for a turn start a lane change at those speeds.
3. **An automatic lane change also needs a lane there (`lane_there`, 8 of the last 10 model frames); a nudge doesn't.** The model always draws the far lane line about 3 m out, even with no lane (a "lane" left of the left lane on every frame), so never judge by the line's width alone: the road edge past our line (≥4.5 m, a shoulder is ≤3.5 m) or a far line the model is ≥30% sure of with ≥2.7 m of room decides. Replayed over routes 21–2e: 73 of 74 logged lane changes pass. Keep the lane history running every model frame (`AutoLaneChange.observe`), or the check has nothing to go on at the blinker.
4. **The steering resume glow (`hud/edge_glow.py` `ResumeGlow`, `lateral/resume_shm.py`) only changes the edge glow's color in the window between blinker off and steering back; no extra element (the 1.1.11 bottom bar is gone since 1.1.12).** Its fill is `max(ModelSettle.progress, time / timeout)`, never below how far the wait is: it must be computed from the same values `BlinkerPauseLateral.update` releases on, never a separate estimate. It fades from the steering-off color (gray with ACC, deep blue without) at most 80% of the way to the steering color; the full color and the brighter snap come only once `CC.latActive` is true (Hardware rule 2: anything that says the car steers comes from `CC.latActive`).

## Longitudinal Rules

1. **The K5's longer lookahead (`apex.long_lookahead`) is for the planner's own target only.** Do not raise `CP.longitudinalActuatorDelay`: modeld feeds it to the driving model as an input, and no car in opendbc uses more than 0.5 s, so a larger value is outside what the model was trained on.
2. **`BrakeRelease` may only hold braking a little longer, never add any.** Stops and launches (below 3 m/s), pedals and disengaged frames pass straight through.
3. **A real radar can go quiet, and a quiet radar raises no error.** The K5 reads its Mando radar's points (`MANDO_RADAR`, which stock openpilot does not). `radarTracks` is only sent when a full radar frame arrives, so a silent radar used to stop it without any CAN error: radard marked radarState invalid and plannerd's outputs followed (*incident `1.1.2`:* "Communication Issue Between Processes: longitudinalPlan, radarState, driverAssistance" mid-drive). *Finding (since 12/18 22:22, route `00000025`):* panda bus 1 itself is dead (`pandaStates.canState1` error passive, receive errors 127, ~1 M errors a drive, no frames), so the radar points never reach the comma and fingerprinting sets `radarUnavailable`: stock's camera-only path. That is wiring, not software; check `canState1` before blaming radar code. `hyundai/radar_interface.py` now falls back to empty radar data at 20 Hz after 0.2 s (camera-only leads, like a stock K5) and logs `apex radar:` on both edges. Keep that fallback. *Recovered (by 12/21, routes `0000002f`, `00000033`):* bus 1 carries all 32 tracks again. Since `1.1.13` a summary (`apex radar: N frames, N with points, max N, ..., track states`) is logged after 5 s and every 60 s; read that first.
4. *Incident (`1.0.0`–`1.0.9`):* braking started late and kept building, then dropped all at once when the lead left. Brake changes need a drive log (planned vs commanded vs measured accel) before and after. The drive uploader exists so that log can be read without SSH.
5. **`BrakeAssist` only ever lets go while the plan eases or once the car brakes harder than asked.** *Incident (`1.1.4`, "braking felt weary"):* as a lead pulled away and the plan eased to −0.6, the car was still slow to release, so the boost read that as a shortfall and grew back to its max, holding −1.3. Its reference model is deliberately earlier than the fitted K5 (~0.4 s / 0.5 m/s³ / 0.5 s, ~80% delivered): a replay with the fitted model shed speed later (2.6 vs 1.65 m/s over the plan). Replay a logged drive through any `BrakeAssist` change (the planned target is the input, so the old and new versions can be compared) before shipping.
6. **A driver +/- press while SLA sets the speed always wins: SLA goes `inactive` until the next limit change asks again.** *Incident (`1.1.8`, "it forcefully bumps it down on me around 39 mph"):* the Funnypilot port added the press to SLA's target as a delta, so while SLA walked the set speed from 40 down to a 30 zone, each + press was undone within seconds (route `0000002b`). Never let an automatic set-speed feature undo a button the driver just pressed.
7. **Downhill coast only ever raises the cruise target (and the model's while it isn't asking to slow); the lead MPC, curves, stops and BrakeAssist keep braking exactly as stock.** On the Hyundai `aReqValue` is an acceleration the car holds, so `0` downhill means braking: coasting means asking for the car's own roll (`natural_accel`, fitted from the driver coasting, routes 21–2e). Don't use `carControl.orientationNED` pitch as the grade directly: on the K5 it reads 1.1–1.7° nose-up (varies by drive), so the offset is learned against GPS. *Replay (routes 21–2e):* on 55 s of real descents (−2.7 to −4.9°) the logged drive braked down to −0.34 m/s² where coasting asks +0.2..+0.4; it never came on for flat road or behind a lead. A driver −/gas press wins until the speed is back at the set speed (rule 6).

## Drive Upload Rules

1. **The Worker address and token never go in git: the repo is public.** They live in `/data/apex/drives_cloud.json` (mode 600, set from the Web UI or over SSH) or Funnypilot's `/data/funnypilot_harvest/cloud.json`. The Web UI only ever returns status.
2. **`apex_drive_upload` holds no messaging subscription, runs only with `IsOffroad` on unmetered Wi-Fi, and is in selfdrived's ignored processes.** Never gate driving on it. Free-space pressure always deletes; only the 7-day expiry waits for uploads (30 days at most).

## Keep the Peace (Fallback Rules)

The user's rule: when something fails, fall back safely, keep driving, and bring the feature back once it works again, the way Jetlink drops to the small model and the K5 radar drops to camera-only leads. Losing a feature for a while is fine; losing openpilot itself is not.

1. **Every Apex hook inside a driving process (controlsd, plannerd, radard, card, selfdrived, modeld, ui) runs through `apex/fallback.py`'s `Fallback`** or an equivalent try/except with a stock fallback. On an exception or non-finite number it returns the stock value, then tries the feature again after 2, 5, 15, 30, 60 s (a clean minute resets that). Failures and returns are logged (`apex fallback:`) and listed in the Web UI ("Failed in the last 24 h", `/api/fallbacks`). New hooks get one too (`test_driving_processes_guard_apex_hooks`).
2. **The fallback is always what stock openpilot does, never something new.** Blinker pause broken: steering doesn't pause (stock). Steering filters broken: stock torque controller. SLA broken: set speed stays where SLA left it. MADS broken: steer only with ACC, like stock (`MadsController.fail_safe`), with "Steering Assist Temporarily Unavailable" if it was steering on its own. Edge glow broken: the stock status ring returns. Picked small model broken mid-drive: the built-in model, for the rest of that drive.
3. **Coming back must be smooth and must never start anything on its own.** Each `on_resume` lines the feature's state up with what stock was doing: filters restart from the current command, BrakeAssist from zero extra, SLA is a fresh instance that asks again (and skips old button presses), MADS keeps exactly what is steering (`MadsController.resume`: armed if ACC was steering, else off until the LFA button), a pending auto lane change is dropped. When a retry replaces an object, look it up at call time (a bound method would call the old one).
4. **Crashed processes are started again (`apex/revive.py`, called from `ensure_running` in `system/manager/process.py`)** after 1, 2, 5, 10, 30 s. Only processes that are safe to start with the car running: controlsd, plannerd, radard, selfdrived, modeld, dmonitoringd, ui, soundd and the Apex daemons. Never card (car interface init and the K5 radar knockout with the ignition on can latch a cruise fault), pandad, or the hardware daemons. A revived process has `APEX_REVIVED` set; modeld must never request an onroad cycle then.
5. **Real faults still fault.** The car's own CAN, the panda, the built-in model, controls mismatch and stale MADS state (selfdrived died) are not add-ons: never wrap those in a fallback.

## Driving Model Rules

1. **OP 1.0's model has its own steering output, and it does not match its plan.**
   - *Incident (`1.0.0`–`1.0.1`):* the funnypilot KnotFilter predicted the next action from the plan's absolute curvature. The steady plan/action gap looked like noise to it, so it held the steering command ~0.15 m/s² off the model, at its limit 23% of the time.
   - *Rule:* code ported from funnypilot may assume the action is computed from the plan. Compare command against `modelV2.action` on a real log before shipping any lateral change.
2. **Older models go through `scripts/apex-build-model`, never a `.pkl` from another fork.** It wraps the original ONNX in 1.0's interface and compiles with our tinygrad. After a tinygrad update, rebuild everything in `/data/apex/models/`.
   - Before offering a model: compare the compiled output with the original ONNX (onnxruntime), and its curvature with a logged drive. Do not add the 2025 `LAT_SMOOTH_SECONDS = 0.1` back, KnotFilter and LatSmoother already cover it.
