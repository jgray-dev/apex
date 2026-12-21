<div align="center">

<img src="assets/icon.svg" alt="Apex" width="84" />

<h1>Apex</h1>

<p>
  <b>Custom Openpilot 1.0 fork for comma 3X (<code>tizi</code>) — prebuilt, zero on-device C++ compilation.</b>
</p>

</div>

## Overview

**Apex** is built directly on top of **Openpilot 1.0 (`release-tizi`, AGNOS 20.8)** and merges custom driving controls, safety firmware, HUD, Jetlink, and Web UI features from **Funnypilot 3.7.14** and **Perihelion**.

See [APEX.md](APEX.md) for the full feature map, architecture, configuration options (`/data/apex/config.json`), and first-drive notes.

### Key Features

- **MADS (Independent Lateral & Longitudinal)** — Steering and cruise are independent: the LKAS/LFA button alone turns steering on and off, and it stays on across brake and cancel. Cruise Main off or Park turns it off. Includes custom prebuilt Panda H7 debug firmware (`panda_h7.bin.signed`) with `ALT_EXP_MADS` + Hyundai Openpilot Longitudinal enabled.
- **No Driver Monitoring / No Seatbelt or TC-ESC-Off Disengagement** — `dmonitoringmodeld` runs only in Driver View; seatbelt and `espDisabled` disengagements are bypassed (`espActive` preserved).
- **K5 Braking** — the planner takes its target `0.8s` ahead in its plan on the K5 (stock `0.5s`) because its brakes answer ~`0.3s` late; braking eases off at most `1.5 m/s³` above 7 mph instead of dropping when the lead leaves; lag-aware `BrakeAssist` adds at most `0.6 m/s²`, lets go gently, and (1.1.6) never adds more while the plan eases or once the car brakes harder than asked.
- **Tuned Lateral Filter Stack** — `KnotFilter`, `LatSmoother`, `BumpDamper`, `SteeringMotionCredit`, `OverrideGate` + `LatHandback`, `EpsTorqueGovernor`, `10 → 0 mph` low-speed torque taper, `0.30s` soft engage ramp (`1.5s` after a blinker), and post-blinker `ModelSettle` hold (back once the model path has been consistent for `0.5s`, `1.5s` after the last flash at most). Live `latAccelFactor` learning preserved.
- **Funnypilot Follow Distances & Cruise UX** — `1.25 / 1.60 / 2.05 s` personalities with `+0.35 s` low-speed cushion and 32% closer on the highway (fades in from 31 to 60 mph), realistic `4.5 m` stopped gap (configurable via `stop_distance_m`), fresh SET `+2 mph`, and retained RES intent.
- **Cruise Holds the Dash Speed** — with openpilot longitudinal, MAX means the number on the dash: the set speed is taken as shown (whole mph) and the learned speedometer over-read (at most 5%) is taken off the target.
- **Downhill Coast (1.1.10)** — going downhill with no lead to close on, cruise lets the car roll up to 10% over the set speed instead of riding the brakes, then rolls back down to the set speed on the flat (no gas, no brakes). Leads, curves and stops still brake as before.
- **Speed Limit Assist (SLA) + Offline OSM Maps** — 2 s `preActive` tap-to-adopt with `%` ratio carry (a new zone asks in the direction the limit changed and carries the set speed's offset from the previous zone), set speed walked to each new target over ~120 m, predictive deceleration ramp + coast-only gas gate, and your +/- press always wins (SLA steps back until the next zone asks again), `pfeiferj/openpilot-mapd`, and offroad Wi-Fi map/model auto-updater.
- **Keeps the Peace** — an add-on that fails hands over to stock openpilot instead of disengaging, then comes back smoothly once it runs again: steering filters, blinker pause, SLA, MADS and the HUD widgets (the picked on-device model falls back to the built-in one for that drive). A K5 radar that goes quiet or has bus errors means camera-only leads until it's back. Driving processes that crash are started again after a short wait (never card or pandad), so a crash costs one disengagement, not the drive. The Web UI lists all of it.
- **Jetlink v0.9.0 with Silent Mid-Drive Swapping** — Run big driving models on your phone over USB-C with `ShadowUpgrade` (40-frame shadow warmup + calm-window silent handover, zero alerts or chimes).
- **Automatic Lane Changes** — With steering on and above `lane_change_min_mph` (45), the blinker starts a lane change after 0.5 s if the model sees a lane there (road edge far enough past the lane line, or the next lane line, like StarPilot's lane detection) and the blind spot is clear (1 s after a car leaves it). No lane: it waits, and a nudge of the wheel still changes lanes. One per blinker use; braking or steering against it holds it off. Below that speed the blinker pauses steering.
- **Steering Resume Glow (1.1.12)** — after the blinker, while steering waits to come back, the edge glow fades from its steering-off color (gray with ACC, deep blue without) toward green (cyan without ACC) as the model gets sure or the 1 s wait runs out, whichever is further. When steering is back it snaps on with a brief brighter green, then settles. No extra on-screen element.
- **HUD & Quiet Alerts** — MADS-aware Edge Glow + Blinker/BSD Side Glows, 3D Follow-Distance Guide Bar, small CAN Brake-Lamp Status Dot (`TCS13.BrakeLight`), sunnypilot-style speed limit sign beside MAX (next limit inside it, thin amber outline, small arrow and countdown while asking, teal ring + "SLA" tab while on), minimal top-right Big-Model icon (shown only on big model, comma 3X `2160×1080`), and quiet routine notices (all faults & critical alerts preserved).
- **Stays Up With the Car Off** — up to 16 h (stock 30 h, but stock's car-battery estimate usually powered it down within an hour or two), so Wi-Fi, the Web UI, SSH and uploads keep working while parked. The car battery under 11.8 V still powers it down. This only helps if the comma still gets power with the car off.
- **Drive Uploads** — with the car off on unmetered Wi-Fi, finished drives (rlog, qlog, preview video; full video optional) go to your own Cloudflare Worker + R2 (Funnypilot's `funnypilot-drives` protocol). Linked from the Web UI; the address and token live only on the device.
- **On-Device Web UI (`http://<comma-ip>:8888`)** — Overview, Branch Flasher, Map Updater, Verify Diagnostics, live WebSocket Bash Terminal (xterm.js), and full HLS Drives Dashcam Viewer (1 Hz telemetry ribbon, Save/Unsave retention, `.tar` download, Delete).

## Verification & Deployment

```bash
# Run host-side hook, bytecode, firmware, and unit/integration checks
./scripts/apex-verify

# Stage & deploy to comma 3X over SSH (see APEX.md for AGNOS 20.8 details)
./scripts/apex-deploy stage
./scripts/apex-deploy agnos     # only if comma 3X is not yet on AGNOS 20.8
./scripts/apex-deploy activate
./scripts/apex-deploy finish
```

## License

MIT — based on [commaai/openpilot](https://github.com/commaai/openpilot). See [LICENSE](LICENSE).
