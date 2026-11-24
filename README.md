# M5Stack ATOM Lite - Homekit

Control a KDK ceiling fan and its light from Apple Home with an **M5Stack ATOM Lite** and an
**M5Stack Unit IR**, running [HAA (Home Accessory Architect)](https://github.com/RavenSystem/esp-homekit-devices).
This replaces the earlier Homebridge + Broadlink RM setup: the ATOM pairs with HomeKit directly, so no
Raspberry Pi or bridge is needed.

The repo also has a 3D-printed housing for the ATOM and the Unit IR (PLA, Bambu Lab A1), with a
tilting IR lid and a hidden Grove cable.

## What's here

| Path | What it is |
|---|---|
| `Ceiling Fan IR → HomeKit Claude Code Handoff.md` | The original brief: hardware, pins, steps and guardrails. |
| `convert_broadlink.py` | Converts the Broadlink fan and light IR codes from the Homebridge config to HAA IR codes (`ir_codes.json`). |
| `build_haa_config.py` | Builds the HAA MEPLHAA config: `haa_config.json`, plus a readable `haa_config.pretty.json`. |
| `verify_config.py` | Checks an HAA config against the Homebridge config, code by code. |
| `haa_config*.json` | The HAA configs. `haa_config.json` is the one in use; the others are earlier variants and backups. |
| `ir_codes.json` | The converted IR codes. |
| `capture_logger.py` | Records HAA logs from USB serial and the UDP network log into one file. |
| `ping_monitor.py` | Pings the ATOM and logs any outages. |
| `docs/` | The setup and how-it-works page (`ceiling-fan-homekit.html`), built by `build_page.py` from `page_template.html`. |
| `housing/` | The printed housing. See below. |
| `config.example.json` | The Homebridge config with the PIN, bridge username, MAC and IP addresses removed. |

## Hardware

- M5Stack ATOM Lite (ESP32-PICO)
- M5Stack Unit IR on the Grove port: TX G26, RX G32
- Powered by USB-C

## Firmware

Flash the official HAA release (`fullhaaboot_esp32.bin`) from the
[HAA releases](https://github.com/RavenSystem/esp-homekit-devices/releases). Only use official release
files. The binary isn't in this repo.

## Building the HAA config

```
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
copy config.example.json config.json      # then paste in your own Homebridge config
.venv\Scripts\python convert_broadlink.py
.venv\Scripts\python build_haa_config.py
.venv\Scripts\python verify_config.py
```

`config.json` is git-ignored because a real Homebridge config holds the bridge PIN and username.
Never commit the Homebridge PIN, the bridge username, your Wi-Fi password or the HomeKit setup code.

## Housing (design A, "Flip-Lid")

- `housing/a_print.py` builds every printable part, runs the full simulation twice (nominal and worst
  case), and exports the STLs to `housing/stl/` only if both runs pass. The simulation covers tilt and
  stops, the tooth-lock hinge, cable room for the 5 mm flat Grove ribbon, concealment (ray test),
  bends and twist, assembly order, holding, the IR beam, tipping and printability.
- `housing/A_print_guide.md`: print settings (Bambu Studio) and assembly steps.
- `housing/stl/`: ready-to-print STLs, including small test pieces.
- `housing/viewer/`: an interactive 3D viewer (`index.html` + `parts.json`). Serve the folder (for
  example `python -m http.server`) and open it in a browser. `export_viewer.py` regenerates `parts.json`.
- `housing/housing-concepts.html`: the first 10 concepts, older geometry.
- `housing/sim_a.py`, `housing/sim_hinge.py`: earlier concept simulations (shared helpers live in `sim_a.py`).

```
.venv\Scripts\python housing\a_print.py
.venv\Scripts\python housing\render_preview.py
.venv\Scripts\python housing\viewer\export_viewer.py
```
