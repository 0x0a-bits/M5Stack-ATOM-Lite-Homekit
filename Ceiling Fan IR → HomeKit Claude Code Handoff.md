# Ceiling Fan IR → HomeKit: Claude Code Handoff

Nov 11, 2026 · @0x0a

## Goal and scope

Replace the Raspberry Pi 4 + Homebridge + Broadlink RM setup with one M5Stack ATOM Lite + Unit IR running HAA (Home Accessory Architect). It must appear in Apple Home natively, with no bridge, as one ceiling fan accessory:

- **Fan service** with an on/off switch and a speed slider in steps that match the fan's real speeds (9 or 10, see Known issues).
- **Lightbulb service** for the fan's built-in light, which uses a single toggle IR code.

Out of scope: the "Storeroom Light" entry in the old config (ignore it), Matter, and Home Assistant. Claude Code does the flashing, code conversion and HAA config. The user does Wi-Fi onboarding, HomeKit pairing and physical testing.

## Hardware

Use the Unit IR on the Grove port, not the ATOM's built-in IR LED. The built-in LED is driven straight from GPIO12 through 22 Ω, so its range is too short. Pin facts below come from M5Stack's product pages and schematics.

| Item | Detail |
| --- | --- |
| Controller | M5Stack ATOM Lite (SKU C008), ESP32-PICO-D4, 4 MB flash, USB-C |
| IR module | M5Stack Unit IR (SKU U002), 940 nm LED switched by an SS8050 transistor, IRM-3638T receiver, rated range under 5 m |
| Grove port pins | GND, 5V, G26, G32 |
| IR TX | G26 (Unit IR yellow wire) |
| IR RX (code capture) | G32 (Unit IR white wire) |
| Built-in IR LED | G12 (do not use for the fan) |
| Button | G39 |
| RGB LED | G27 (SK6812) |

TX = G26 and RX = G32 is inferred by matching the Unit IR wire colours to the ATOM Grove pin order. Confirm it on first capture: if nothing is received on G32, swap the pins.

## Current setup and inputs

Today Homebridge's only job is the `BroadlinkRM` platform plugin (plus the config UI). It drives an IR-only Broadlink RM (`isRFSupported: false`, `isRM4: false`).

| Old accessory | Type | IR codes | Notes |
| --- | --- | --- | --- |
| Fan | `fan`, `stepSize: 10`, `defaultFanSpeed: 50` | `on`, `off`, `fanSpeed10` … `fanSpeed100` (10 direct-set codes) | `fanSpeed90` and `fanSpeed100` appear identical |
| Light | `switch` | `on` and `off` are the same code (toggle), sent with `sendCount: 2`, `interval: 0.1` | Built-in light of the same fan |
| Storeroom Light | `switch` | Codes start `e9`, not `26` | Ignore |

Inputs the user will give you:

1. The Homebridge `config.json`, with `bridge.pin`, `bridge.username` and any credentials removed. The IR hex codes stay in.
2. The ATOM Lite + Unit IR, connected by USB-C to the machine running Claude Code.
3. Wi-Fi details, entered by the user on the device, never pasted into chat or files.

## Task plan

Work in this order and stop for the user at each **User** step. Read the HAA wiki pages in References before each phase rather than relying on memory.

1. **Claude Code — environment check.** Confirm the ATOM's USB serial port appears. Install a driver if it doesn't, and tell the user which port you will use before flashing. Install `esptool` in a virtualenv.
2. **Claude Code — flash HAA.** Download the official ESP32 files from the HAA releases page (the install guide names `haaboot_esp32…bin` and `otamain_esp32…bin`). Take the flash offsets and commands from the HAA installation wiki, never guessed. Show the exact `esptool` command and wait for the user's approval before running it.
3. **User — Wi-Fi onboarding.** Join the `HAA-xxxxxx` access point and enter Wi-Fi details. Report the device's IP or hostname back.
4. **Claude Code — convert codes.** Parse `config.json` and convert each Broadlink hex code to HAA's IR format (see the next section). Save the decoded timings to a working file for review.
5. **Claude Code — write the HAA config (MEPLHAA JSON).** Set the IR TX pin to G26. Create one accessory with a Fan service (speed steps = real speed count) mapped to the speed codes, plus a Lightbulb service that sends the toggle code twice, 100 ms apart. Validate it against the wiki's key names.
6. **Claude Code — push config.** Use the HAA Setup Mode web page (`http://<device>:4567`). Show the user the config before saving.
7. **User — pair in Apple Home** with the HomeKit code HAA reports, then test every speed and the light.
8. **Claude Code — fix failures.** For any code that fails, use HAA's IR/RF Capture Tool (Setup Mode, receiver on G32) while the user presses the real remote. Re-encode the capture and push again.
9. **User — retire the Pi and the Broadlink** after one week of stable use.

## Broadlink to HAA conversion

Convert the existing codes first so the user doesn't have to re-learn everything. Fall back to HAA's capture tool only for codes that fail. Verify every format detail below against the `python-broadlink` source and the HAA IR wiki before relying on it.

Broadlink IR packet layout (expected):

- Byte 0 `0x26` = IR. Byte 1 = repeat count. Bytes 2–3 = payload length, little-endian (`ec01` = 492 bytes).
- The payload is alternating mark/space durations, starting with a mark. Each unit is about 30.45 µs (python-broadlink encodes µs × 269 / 8192). A `0x00` byte means the next two bytes are one big-endian value.
- `0x0d 0x05` ends the signal; anything after it is padding.

What the user's codes look like:

- Each fan and light code holds two copies of a long frame (header mark about 3.5 ms), separated by a gap of about 30 ms (`00 03 d8`). Keep both copies; the remote likely sends the frame twice.
- Carrier is assumed to be 38 kHz.

Targets in HAA: try decoding to an HAA protocol definition first (shorter and more robust). If the protocol doesn't fit, emit HAA RAW codes using the encoding table on the HAA IR wiki. Write a small round-trip test that decodes the Broadlink hex to µs timings and compares them with the HAA output.

## Known issues and guardrails

Open questions to settle during the work:

- [ ] **9 or 10 speeds?** `fanSpeed90` and `fanSpeed100` look byte-identical. Diff them programmatically. If they match, ask the user to test whether the fan has a distinct top speed, then set HAA speed steps to the real count.
- [ ] **Does a speed code change the light?** The frames are long and may carry full remote state. The user should test whether sending a speed code turns the light on or off.
- [ ] **IR range.** The Unit IR is rated under 5 m. The user mounts it in line of sight of the fan's receiver. If commands are flaky, try more repeats before suspecting the codes.

Known limitation: the light is a toggle and the fan has no feedback. Home's state can drift if someone uses the physical remote. Don't try to fix this in software.

Guardrails for Claude Code:

- Ask before any `esptool` write or erase, and confirm the serial port each time.
- Only flash official HAA release files. HAA only installs signed firmware anyway.
- Never write the Homebridge PIN, bridge username, Wi-Fi password or HomeKit setup code into files, commits or logs.
- Take HAA JSON keys, pin settings and flash offsets from the wiki. If the wiki is unclear, say so instead of guessing.
- Leave the Pi and Homebridge running until the user confirms the new device works.

## Done when

- [ ] The ATOM Lite runs HAA, is on Wi-Fi, and is paired directly in Apple Home (no Homebridge).
- [ ] Home shows one fan accessory with a speed slider whose steps match the real speeds, plus a light.
- [ ] Every speed, on, off and the light toggle work from the Home app and Siri at the final mounting spot.
- [ ] Speed codes don't change the light state, or the user has accepted that they do.
- [ ] The HAA config JSON and the conversion script are saved locally with no secrets in them.

## References

- [HAA Infra Red wiki](https://github.com/RavenSystem/esp-homekit-devices/wiki/HAA-Infra-Red): IR formats, RAW encoding, Capture Tool
- [HAA Fan wiki](https://github.com/RavenSystem/esp-homekit-devices/wiki/Fan): speed steps (`e` key)
- [HAA General Configuration](https://github.com/ravensystem/esp-homekit-devices/wiki/general-configuration): IR settings
- [HAA Setup Mode](https://github.com/ravensystem/esp-homekit-devices/wiki/Setup-Mode): web UI on port 4567, capture GPIO
- [HAA Installation](https://github.com/ravensystem/esp-homekit-devices/wiki/installation): ESP32 boot and OTA files
- [HAA releases](https://github.com/RavenSystem/haa/releases)
- [homebridge-broadlink-rm fan docs](https://lprhodes.github.io/slate/): how the old `fanSpeedX` keys behave
