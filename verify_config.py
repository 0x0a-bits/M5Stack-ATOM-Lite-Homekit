"""Check an HAA script against the Homebridge config.json, code by code.

Decodes every HAA protocol command back to bits and compares it with the bits of
the Broadlink hex that Homebridge would send for the same control.
Usage: python verify_config.py [haa_config.json]
"""
import json
import sys
from pathlib import Path

from convert_broadlink import (broadlink_units, split_frames, classify_frame,
                               haa_bits_from_command, haa_decode_us)

HERE = Path(__file__).resolve().parent
haa = json.loads((HERE / (sys.argv[1] if len(sys.argv) > 1 else "haa_config.json")).read_text())
hb = json.loads((HERE / "config.json").read_text(encoding="utf-8"))
plat = next(p for p in hb["platforms"] if p.get("platform") == "BroadlinkRM")
acc = {a["name"]: a for a in plat["accessories"]}
fan_hex, light_hex = acc["Fan"]["data"], acc["Light"]["data"]["on"][0]["data"]


def frames_bits(hexcode):
    frames, _ = split_frames(broadlink_units(hexcode)["units"])
    return [classify_frame(f["pulses"])[1] for f in frames]


ok_all = True


def check(label, item, hexcode):
    global ok_all
    bits, frames = haa_bits_from_command(item["c"]), frames_bits(hexcode)
    ok = all(bits == fb for fb in frames) and item["r"] >= len(frames)  # >= : extra repeats allowed
    ok_all &= ok
    print(f"{'OK ' if ok else 'BAD'} {label:32} {len(bits)} bits, {item['r']} frames, {item['d']} ms apart")


def to_bytes(bits):
    return [int("".join(map(str, bits[i:i + 8]))[::-1], 2) for i in range(0, len(bits), 8)]


def check_on_at(label, item, pct):
    """Speed entry = the learned "on" code with byte 6 = fanSpeed<pct>'s speed byte, checksum recomputed
    (byte 14 = XOR of bytes 0-13, XOR 0x22). The KDK remote sends its whole state in every code."""
    global ok_all
    want = to_bytes(frames_bits(fan_hex["on"])[0])
    want[6] = to_bytes(frames_bits(fan_hex[f"fanSpeed{pct}"])[0])[6]
    x = 0
    for b in want[:14]:
        x ^= b
    want[14] = x ^ 0x22
    got = to_bytes(haa_bits_from_command(item["c"]))
    ok = got == want and item["r"] >= 2
    ok_all &= ok
    print(f"{'OK ' if ok else 'BAD'} {label:32} on + speed byte {want[6]:02X}, {item['r']} frames, {item['d']} ms apart")


services = haa["a"]
fan, light = services[0], services[1]
check("fan off -> off", fan["0"]["i"][0], fan_hex["off"])
if "1" in fan:
    on_items = fan["1"]["i"]
    on_key = next(k for k, v in fan_hex.items() if k != "on"
                  and haa_bits_from_command(on_items[0]["c"]) == frames_bits(v)[0]) \
        if haa_bits_from_command(on_items[0]["c"]) != frames_bits(fan_hex["on"])[0] else "on"
    check(f"fan on -> {on_key}", on_items[0], fan_hex[on_key])
snaps = []
for y in fan["y0"]:
    # "e":10 -> v is a step (v*10 %); "e":100 -> v is a minimum percent, code = next 10%.
    pct = y["v"] * 10 if fan.get("e", 100) <= 10 else -(-y["v"] // 10) * 10
    act = y["0"]
    if "i" not in act and "m" in act and act["m"][0][0] == 0:  # per-value snap entry, no IR
        tgt = act["m"][0][1]
        want = 10 if y["v"] < 15 else min(100, (y["v"] + 5) // 10 * 10)
        ok = tgt == want and any(z["v"] == tgt and "i" in z["0"] for z in fan["y0"])
        ok_all &= ok
        snaps.append(ok)
        if not ok:
            print(f"BAD fan {y['v']}% snaps to {tgt}% (want {want}%)")
        continue
    if "i" in act and "m" in act and act["m"][0][0] == 0:  # entry that sends and snaps
        pct = 10 if y["v"] < 15 else min(100, (y["v"] + 5) // 10 * 10) if len(fan["y0"]) == 100 else pct
        ok = act["m"][0][1] == pct
        ok_all &= ok
        print(f"{'OK ' if ok else 'BAD'} fan band from {y['v']}% snaps slider to {act['m'][0][1]}%")
    if "i" in act and y["v"] % 10 == 0 and len(fan["y0"]) == 100:
        pct = y["v"]
    if "m" in act and "i" not in act:  # speed step notifies a hidden helper switch
        target, value = y["0"]["m"][0]
        helper = services[target - 1]
        ok = value == 1 and helper["t"] == 1 and helper.get("h") == 0
        ok_all &= ok
        print(f"{'OK ' if ok else 'BAD'} fan {pct}% -> helper service {target} ON (hidden switch)")
        items = helper["1"]["i"]
    else:
        items = y["0"]["i"]
    if len(items) == 1 and haa_bits_from_command(items[0]["c"]) != frames_bits(fan_hex[f"fanSpeed{pct}"])[0]:
        check_on_at(f"fan {y['v']}% -> on at speed {pct}", items[0], pct)
        continue
    if len(items) == 2:
        check(f"fan {pct}% -> on", items[0], fan_hex["on"])
    check(f"fan {pct}% -> fanSpeed{pct}", items[-1], fan_hex[f"fanSpeed{pct}"])
if snaps:
    print(f"{'OK ' if all(snaps) else 'BAD'} {len(snaps)} in-between slider values snap to the nearest 10% (no IR)")
if "i" in light and "0" not in light:
    print(f"OK  light is a push button: returns to off after {light['i']} s (inching)")
for key, name in (("1", "on"), ("0", "off")):
    for n, item in enumerate(light.get(key, {}).get("i", []), 1):
        check(f"light {name} send {n} -> toggle", item, light_hex)
p = haa["c"]["p"]
print("protocol us (hdr mark/space, 0 mark/space, 1 mark/space, footer):",
      [haa_decode_us(p[i:i + 2]) for i in range(0, len(p), 2)])
print("fan:", {k: fan[k] for k in ("t", "e", "s", "xa")}, "| light:", {k: light[k] for k in ("t", "s", "xa")},
      "| c:", {k: v for k, v in haa["c"].items() if k != "p"})
print("ALL MATCH" if ok_all else "MISMATCH FOUND")
sys.exit(0 if ok_all else 1)
