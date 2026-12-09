"""Build the HAA MEPLHAA script that replicates the Homebridge BroadlinkRM setup.

Run convert_broadlink.py first (it writes ir_codes.json).

What Homebridge did (homebridge-broadlink-rm-pro 4.4.21 source, checked 2026-11-21:
accessories/fan.js, accessories/switch.js, accessories/accessory.js, base/accessory.js):
  Fan (Fanv2)
    Active on  -> send "on" hex;  Active off -> send "off" hex
    RotationSpeed (minStep = stepSize 10) -> send the closest "fanSpeedNN" hex,
      skipped if it is the same speed as last sent (reset when turned off)
    defaultFanSpeed only applies with alwaysResetToDefaults (not set) -> no effect
  Light (Switch)
    on and off both send the same toggle hex, sendCount 2, interval 0.1 s
    the accessory-level "interval": 1 is not read by switch.js -> no effect
  Both: allowResend default true; persistState true (state kept across restarts);
    resendHexAfterReload false (nothing sent after a restart)
  All sends go through one mutex per Broadlink, so codes never overlap.

HAA mapping (HAA wiki keys, checked 2026-11-21):
  "c": "io" [[gpios], mode 2 = output], "t" IR TX GPIO, "p" IR protocol, "o" log output
  Fan "t":65, "e" speed steps, "0" off action, "y0" wildcard per step "v"
  Switch "t":1, "0"/"1" actions
  "s":5  initial state = last state before restart     (= persistState true)
  "xa":0 don't execute actions on boot                  (= resendHexAfterReload false;
         HAA's default would send fan "off" and the light *toggle* on every boot)
  "i" IR action list: "c" protocol command, "r" repeats, "d" ms between repeats.
         Items in one list are sent one after another.

HAA has no send queue: when the fan turns on it runs action "1" and the speed
wildcard in parallel, and the network log showed both codes transmitted at once.
So action "1" is left out and each speed step sends on + speed in one list.
"on" is absolute (off is a separate code), so resending it while running is safe.

Findings from testing on HAA 12.19.1:
  - A Switch whose action uses a RAW "w" code is rejected (boots to Setup Mode);
    protocol "c" commands work.
  - One Broadlink send = the frame twice, ~30 ms apart = {"c":..., "r":2, "d":30}.
"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
IR_TX_GPIO = 26        # Unit IR on the Grove port (yellow wire); confirmed by camera
SPEED_STEPS = 10       # Homebridge stepSize 10 -> 10%..100%. fanSpeed90 and
                       # fanSpeed100 are byte-identical, so steps 9 and 10 match.
LOG_OUTPUT = 0         # 0 = off. 4 = network log (view: UDP port 45678) for debugging only:
                       # suspected of contributing to ~20 s Wi-Fi drops on fan on/off.

ir = json.loads((HERE / "ir_codes.json").read_text(encoding="utf-8"))
p, cmd = ir["haa_protocol_p"], ir["haa_commands"]
# Gap between the two frames of one Broadlink send (984 units ~= 30 ms).
FRAME_GAP_MS = round(ir["decoded_units"]["fan.on"]["frames"][0]["gap_after_units"] * ir["tick_us"] / 1000)


FAN_FRAMES = 3        # fan codes: one extra frame beyond the remote's 2, for margin at
                      # range (handoff: "try more repeats before suspecting the codes").
                      # Safe: on/off/speed codes set a state, they don't toggle.


# ---- "on at speed N" (2026-12-09) ---------------------------------------------------
# The KDK remote sends its whole state in every code: byte 6 is the fan speed (0x21..0x29)
# even in the "on", "off" and light codes. The learned "on" code says speed 4 (0x24), so
# "on, then fanSpeedNN" told the fan "on at speed 4" and the speed code that followed
# straight after was dropped (user test 2026-12-09: one beep, speed never changed, also
# for exact Siri values). Fix: one code per change, the "on" code with byte 6 set to the
# wanted speed and the checksum recomputed (byte 14 = XOR of bytes 0-13, XOR 0x22: holds
# for all 13 learned codes). Bytes are sent least significant bit first.
from convert_broadlink import haa_bits_from_command, haa_command_from_bits  # noqa: E402


def _bytes_of(code):
    bits = haa_bits_from_command(code)
    assert len(bits) == 120, len(bits)
    return [int("".join(map(str, bits[i:i + 8]))[::-1], 2) for i in range(0, 120, 8)]


def _code_of(byts):
    bits = [int(c) for b in byts for c in f"{b:08b}"[::-1]]
    return haa_command_from_bits(bits)


def _checksum_ok(byts):
    x = 0
    for b in byts[:14]:
        x ^= b
    return x ^ 0x22 == byts[14]


def on_at(pct):
    """The learned "on" code with byte 6 = the speed byte of fanSpeed<pct>."""
    on = _bytes_of(cmd["fan.on"])
    speed = _bytes_of(cmd[f"fan.fanSpeed{pct}"])[6]
    out = on[:]
    out[6] = speed
    x = 0
    for b in out[:14]:
        x ^= b
    out[14] = x ^ 0x22
    code = _code_of(out)
    back = _bytes_of(code)
    assert back == out and _checksum_ok(back), pct
    assert [i for i in range(15) if back[i] != on[i]] in ([], [6, 14]), pct
    return code


for _name, _code in cmd.items():
    assert _checksum_ok(_bytes_of(_code)), _name
assert on_at(40) == cmd["fan.on"], "on at speed 4 must reproduce the learned on code"
ON_AT = {pct: on_at(pct) for pct in range(10, 101, 10)}


def broadlink_send(code, frames=2):
    """One Broadlink send of a learned code: the frame repeated, FRAME_GAP_MS apart."""
    return {"c": code, "r": frames, "d": FRAME_GAP_MS}


def fan_send(code):
    return broadlink_send(code, FAN_FRAMES)


# Fan logic (tested 2026-11-21):
#   - Speed codes don't start the fan (fanSpeed40 as "On" left it off), so turning
#     on needs the "on" code. The "on" code itself carries speed 4 (byte 6 = 0x24).
#   - When the fan turns on with the slider above 0, HAA fires "1" and the speed
#     wildcard together and the network log shows only ONE IR transmission: one of
#     the two is dropped. So both paths start with "on":
#       On  ("1")        -> on
#       Slider 10..100%  -> on, then fanSpeedNN (one sequential list)
#       Off ("0")        -> off
#     Whichever path survives, the fan starts. "on" is absolute (off is a separate
#     code), so resending it while running is harmless.
# Speed scale: with "e":10 HAA reports the raw step (0..10) to HomeKit and the Home
# app labels it as a percent (50% showed as "5%"). So use HAA's default "e":100
# (true 0..100%) and pick the closest learned code like Homebridge's setFanSpeed:
# wildcard "v" is a minimum value, the highest matching one fires.
#   1-14% -> 10 code, 15-24% -> 20 code, ... 85-94% -> 90 code, 95-100% -> 100 code
SPEED_THRESHOLDS = {1: 10, 15: 20, 25: 30, 35: 40, 45: 50, 55: 60, 65: 70, 75: 80, 85: 90, 95: 100}

# Slider: "e":10 was tested after a fresh re-pair (2026-11-22) and Home showed 0-10%:
# HAA reports the raw step to HomeKit, so a 0..100 slider in 10% jumps is not
# possible. Instead: "e":100 (0..100%) and each band snaps the fan's own speed to
# its 10% value with a service notification to itself ("m":[[0, pct]], target 0 =
# own service; Fan notification 1..100 = set target speed). The same band is
# already active, so the r:0 wildcard doesn't fire again.
SNAP_TO_TENS = True

fan = {
    "t": 65,
    "e": 100,
    "s": 5,
    "xa": 0,
    "0": {"i": [fan_send(cmd["fan.off"])]},
    # Homebridge sends "on" then the speed hex, serialized by the Broadlink mutex.
    # HAA fires "1" and the speed wildcard simultaneously (no queue), so "on" and the
    # speed code collided and On failed (also with "1" = on alone, 2026-11-22).
    # Replica: no "1"; the wildcard (which fires at turn-on, restoring the last
    # speed) sends on (one press) then the speed code, in order.
}


def nearest_ten(v):
    return 10 if v < 15 else min(100, (v + 5) // 10 * 10)


if SNAP_TO_TENS:
    # Band wildcards (r:0) only fire when the value enters a *different* band, so
    # 50 -> 54 never snapped. One entry per value 1..100 instead: values that are
    # not a multiple of 10 only snap to the nearest ten ("m" to own service, no IR);
    # the snapped value's entry (10, 20, ... 100) then sends on + speed. One IR set
    # per release.
    # Every value sends "on at speed <nearest ten>" itself (so it no longer depends on the
    # snap firing the ten's entry), and values between tens also snap the slider. If the
    # snap does fire the ten's entry, the fan gets the same code twice: harmless.
    def y0_entries(every_value):
        """Tens send "on at speed N". Other values snap the slider to the nearest ten; with
        every_value they also send that ten's code themselves (bigger script, ~11 KB)."""
        out = []
        for v in range(1, 101):
            t = nearest_ten(v)
            if v == t:
                out.append({"v": v, "0": {"i": [fan_send(ON_AT[t])]}})
            elif every_value:
                out.append({"v": v, "0": {"i": [fan_send(ON_AT[t])], "m": [[0, t]]}})
            else:
                out.append({"v": v, "0": {"m": [[0, t]]}})
        return out
    fan["y0"] = y0_entries(False)
else:
    fan["y0"] = [{"v": v, "0": {"i": [fan_send(ON_AT[pct])]}} for v, pct in SPEED_THRESHOLDS.items()]
helpers = []


# Light (KDK U48FP): each remote press steps High -> Medium -> Low -> Off, so the
# light has no on/off state HomeKit can track. Make it a momentary push button: a
# Switch whose "1" sends ONE remote press (the toggle frame twice, 30 ms apart, as
# the remote does) and which returns to off after LIGHT_INCHING_S ("i" = inching
# time; runs action "0", which is empty). Home therefore always shows it off.
# (Before 2026-11-22 it sent two presses per tap to skip a level, which drifted
# out of step whenever one press was missed.)
LIGHT_INCHING_S = 0.5


def light(sends=1):
    act = {"i": [broadlink_send(cmd["light.toggle"])] * sends}
    return {"t": 1, "s": 0, "xa": 0, "i": LIGHT_INCHING_S, "1": act}


# Wi-Fi hardening (General-Configuration): "d":0 disables Wi-Fi modem sleep (wiki:
# some networks are incompatible with it); "e":3 sends a gratuitous ARP every 3 s
# (wiki: helps "keep WiFi connectivity and avoid disconnections in noise
# environments"). Added after ~20 s Wi-Fi drops following fan on/off commands.
cfg = {"io": [[[IR_TX_GPIO], 2]], "t": IR_TX_GPIO, "p": p, "o": LOG_OUTPUT, "d": 0, "e": 3}

variants = {
    # Light: momentary push button, one remote press per tap.
    "haa_config.json": {"c": cfg, "a": [fan, light(1)] + helpers},
    # Alternative: two presses per tap (the old Homebridge sendCount 2 behaviour).
    "haa_config_light_double.json": {"c": cfg, "a": [fan, light(2)] + helpers},
    # Fallback if the slider still misses: every slider value sends its own code (~11 KB script).
    "haa_config_every_value.json": {"c": cfg, "a": [dict(fan, y0=y0_entries(True)), light(1)] + helpers},
}
for name, script in variants.items():
    compact = json.dumps(script, separators=(",", ":"))
    (HERE / name).write_text(compact, encoding="utf-8")
    print(f"{name}: {len(compact)} bytes")
(HERE / "haa_config.pretty.json").write_text(json.dumps(variants["haa_config.json"], indent=1), encoding="utf-8")
