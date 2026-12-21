# Apex

**Apex** is a custom driving stack layered cleanly on **Openpilot 1.0 (`release-tizi`, prebuilt for comma 3X)** with **zero on-device C++ compilation** — combining Openpilot 1.0's Autospeed, Scarab model, and Raylib UI with the best road-proven features from **Funnypilot 3.7.14** and **Perihelion**.

## Features Included

### Core Driving & Safety
- **No Driver Monitoring** — `dmonitoringmodeld` runs only in Driver View (`IsDriverViewEnabled`); `dmonitoringd` publishes a clean 20 Hz benign stub (`openpilot/apex/dm_stub.py`), freeing compute and eliminating DM/sleep lockouts.
- **No Seatbelt Disengagement** — masked at source in `card.py` and guarded in `car_events.py`.
- **No TC/ESC-Off Disengagement** — `espDisabled` ignored in `car_events.py` (`espActive` preserved).
- **Independent Lateral & Longitudinal (MADS)** — full hardware-enforced MADS (`panda_h7.bin.signed` compiled with `ALLOW_DEBUG` + `ALT_EXP_MADS`, plus `openpilot/apex/mads.py`). Cruise Main arms lateral; lateral stays active across brake/cancel/cruise-off; LKAS/LFA button toggles lateral independently; `steer_limited_by_safety` fixed for lateral-only drives.
- **Closed-Loop Brake Verification (`BrakeAssist`)** — Perihelion v3 K5-fitted lag-aware closed-loop brake assist (`0.30 s` delay, `0.8 m/s³` build rate, `0.30 s` tau, integral-only `KI=3.0`, max `+0.6 m/s²` extra released at `1.5 m/s³`, bounded at `-3.5 m/s²`, low-speed fade `<7 mph`, instant reset on pedals; since 1.1.6 it only lets go while the plan eases or the car already brakes harder than asked, so it never grows back as a lead pulls away). On the K5 the planner takes its target `0.8 s` ahead (stock `0.5 s`; the driving model keeps `0.5 s`), and `BrakeRelease` eases braking off at most `1.5 m/s³` above 7 mph.
- **2021 Kia K5 / Hyundai** — `HyundaiFlags.MANDO_RADAR` enabled (`RADAR_TRACK_500..51F` on bus 1, automatic vision fallback; a radar that goes quiet for 0.2 s (1.1.3) or sends a frame with bus errors (1.1.4) gives camera-only leads instead of a commIssue or CAN Error); brake-with-lead `CLU11 CANCEL` disengage chime silenced; actual CAN `TCS13.BrakeLight` published to `/dev/shm/apex_brake`.
- **Keep the Peace (`openpilot/apex/fallback.py`, 1.1.4/1.1.5)** — every Apex add-on inside a driving process falls back to stock openpilot on an error instead of taking the process (and the engagement) down, and is tried again after 2..60 s, picking up smoothly from what stock was doing: steering filters → stock torque controller, blinker pause → no pause, SLA → set speed held (asks again when back), MADS → steer with ACC only (keeps what's steering when back), HUD widgets → hidden (stock status ring returns), picked small model → built-in model for that drive. Crashed driving processes (controlsd, plannerd, radard, selfdrived, modeld, ui, soundd, Apex daemons; never card or pandad) are started again after 1..30 s (`openpilot/apex/revive.py`). The Web UI lists both.

### Lateral Smoothing & Comfort
- **Funnypilot 3.7.14 Lateral Filter Pipeline** (`openpilot/apex/lateral/`): zero-lag predictive `KnotFilter`, C1 monotone cubic `LatSmoother`, IMU `BumpDamper`, signed `SteeringMotionCredit` (for K5's unsigned `SAS_Speed`), graded `LatHandback` + integrator bleed, and K5 `EpsTorqueGovernor` (applied last). `torqued` continues live-learning `latAccelFactor`.
- **Low-Speed Torque Taper (10 → 0 mph)** — linear 100% @ 10 mph → 50% @ 5 mph → 0% @ 0 mph.
- **0.3 s Soft Engage Ramp + Funnypilot `ModelSettle` Post-Blinker Hold** — lateral pauses on blinker below `lane_change_min_mph` (45; above it the blinker changes lanes, automatically only into a lane the model sees: road edge ≥4.5 m past the lane line, or a far line it is ≥30% sure of with ≥2.7 m of room, 8 of the last 10 frames — 1.1.11), stays off after blinker turns off until `ModelSettle` confirms consistent/accurate predictions (`0.5 s` of agreement, which can start before the blinker goes off; `1.5 s` after the last flash at most), then ramps torque `0 → 100%` over `1.5 s` (`0.30 s` on a normal engage).

### Longitudinal, Follow Distances & Speed Limit Assist
- **Openpilot 1.0 Native Autospeed** — untouched planner + `BrakeAssist`.
- **Downhill Coast (`openpilot/apex/downhill_coast.py`, 1.1.10)** — on a hill steep enough that the car would speed up with neither pedal (gravity beats the K5's fitted rolling + air resistance, `0.29 + 0.000135·v²` m/s², about 2.2° at 55 mph), cruise asks for exactly that natural roll instead of braking and lets the speed rise to `downhill_coast_pct` (10%) over the set speed, braking only at that cap; after the hill it rolls back down to the set speed instead of braking. The model's target is lifted to match only while it isn't asking to slow; the lead MPC, curves, stops and BrakeAssist brake exactly as before. Off (stock) with a lead within 3 s or one it would reach within 20 s, after a −/gas press until back at the set speed, while SLA lowers the speed, below 18 mph, and until the pitch offset is known: `carControl` pitch reads 1.1–1.7° nose-up on the K5, so it is learned against GPS vertical speed and kept in `/data/apex/coast_pitch_bias.json`. `downhill_coast: false` in `/data/apex/config.json` turns it off.
- **Funnypilot 3.7.14 Follow Distances + Realistic Stop Gap** — Aggressive `1.25 s`, Standard `1.60 s`, Relaxed `2.05 s`, `+0.35 s` low-speed cushion (`4..14 m/s`), 32% closer on the highway (`14..27 m/s`), `4.5 m` stopped gap (~1 car length, configurable via `stop_distance_m` in `/data/apex/config.json`), `relaxed jerk_factor = 2.0`.
- **Fresh SET +2 mph & Retained RES Intent** (`cruise.py`).
- **Funnypilot Speed Limit Assist (SLA)** (`openpilot/apex/sla/`) — 2 s `preActive` arrow tap-to-adopt (Funnypilot: 6 s; a new zone asks in the direction the limit changed and carries the offset from the previous zone; set speed walked to each new target over ~120 m at 0.3..0.8 m/s²) (adopts set speed unchanged, carries `%` offset across zones), predictive set-speed ramp ahead of slower/faster zones (arriving 3 s early, monotone latch, dropout grace; a +/- press while SLA sets the speed hands it back to the driver until the next zone asks again, 1.1.9), coast-only pre-zone gas gate, supervised `pfeiferj/openpilot-mapd`, and offroad Wi-Fi map/model auto-updater.

### Jetlink (Phone Big Models)
- **Jetlink v0.9.0** (`jetlink_repo/` + `openpilot/apex/jetlink/`) — runs big models on your phone over USB-C without custom `params_keys.h`.
- **Silent Mid-Drive Model Swapping (`ShadowUpgrade`)** — runs big model in shadow for 40 frames (2 s) while the small model drives, then swaps seamlessly at the next calm window with zero alerting or disengaging. Fallback to small model is instantaneous and silent.

### Onroad HUD & Web UI
- **Onroad HUD** (`openpilot/apex/hud/`, sized for comma 3X `2160×1080`): FunnyPilot Edge Glow (MADS-aware colors, breathing override, pulsing amber blinker & sliding red BSD side glows), 3D road-projected Follow-Distance Guide Bar, small bottom-left CAN Brake-Lamp Status Dot, Steering Resume Glow (only between blinker off and steering back the edge glow fades from gray/deep blue toward green/cyan by `max(ModelSettle progress, time through the 1 s wait)`, then snaps on with a brief brighter green once `CC.latActive` — 1.1.12, replaced 1.1.11's bottom bar), sunnypilot-style speed limit sign beside MAX (MUTCD/Vienna, next limit + distance inside it within 400 m, thin amber outline, small arrow and countdown bar while asking, teal ring + "SLA" tab with offset while on), minimal top-right Big-Model spark icon (shown only when a big model is active), and UI peace updates (quiet routine alerts, silent `speedTooHigh`, hidden `Offroad_UploadsIgnored`).
- **Web Dashboard (`http://<device-ip>:8888`)** (`openpilot/apex/web/`): 100% Python stdlib HTTP + WebSocket server with Overview, Branch Flasher, Update Maps, Restart/Reboot, **Drives HLS Dashcam Viewer** (video playback, 1 Hz telemetry scrub ribbon, Save/Unsave protection wired into `deleter.py`, streamed `.tar` downloads, Delete), **WebSocket PTY Terminal**, and **Verify Diagnostics**.

## Quick Deploy to comma 3X (Zero On-Device Compile)

```bash
DEVICE=comma@<device-ip> scripts/apex-deploy stage
DEVICE=comma@<device-ip> scripts/apex-deploy agnos
DEVICE=comma@<device-ip> scripts/apex-deploy activate
ssh comma@<device-ip> sudo reboot
DEVICE=comma@<device-ip> scripts/apex-deploy finish
```
