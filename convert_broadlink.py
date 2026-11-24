"""Convert the Homebridge BroadlinkRM fan/light IR codes to HAA IR protocol codes.

Reads only the Fan and Light "data" entries from config.json (never the bridge
block), decodes each Broadlink packet to timings, fits them to an HAA 2-bit
protocol (header, bit 0, bit 1, footer), encodes HAA commands, and round-trips
the result back to timings to check it against the Broadlink original.

Sources (checked 2026-11-21):
  python-broadlink broadlink/remote.py  data_to_pulses(): 0x26 = IR, bytes 2-3 =
      payload length (LE), 0x00 escapes a 2-byte big-endian value.
  HAA wiki  HAA-Infra-Red, HAA-IR-Encoder-Table, HAA-IR-Protocol-Multiplier-Table,
      General-Configuration (Infra-red), Accessory-Configuration (Send IR Code).

Usage:  python convert_broadlink.py [--tick 30.45] [--out ir_codes.json]
"""
import argparse
import json
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent

# HAA IR Encoder Table: value N (multiple of 5 us) -> two base-83 digits of N/5.
# Digit alphabet read off the wiki table (0->"00", 5->"0A", 135->"0a",
# 265->"01", 310->"0+", 415->"A0"); checked against wiki examples below.
HAA_DIGITS = ("0ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz"
              "123456789+/!@#$%&()=?*,.;:-_<>")
assert len(HAA_DIGITS) == 83


def haa_encode_us(us: float) -> str:
    n = int(round(us / 5.0))
    if not 0 <= n < 83 * 83:
        raise ValueError(f"{us} us out of HAA encoder range")
    return HAA_DIGITS[n // 83] + HAA_DIGITS[n % 83]


def haa_decode_us(code: str) -> int:
    return 5 * (HAA_DIGITS.index(code[0]) * 83 + HAA_DIGITS.index(code[1]))


# Wiki worked examples must round-trip exactly.
for _us, _c in ((3550, "Ht"), (1675, "DC"), (500, "AQ"), (360, "0="), (365, "0?"),
                (1250, "CA"), (470, "AK")):
    assert haa_encode_us(_us) == _c, (_us, _c, haa_encode_us(_us))


# HAA IR Protocol Multiplier Table, 2-bit protocol: letter = bit value x count.
def haa_command_from_bits(bits):
    out, i = [], 0
    while i < len(bits):
        b, run = bits[i], 1
        while i + run < len(bits) and bits[i + run] == b and run < 26:
            run += 1
        out.append(chr((ord("A") if b else ord("a")) + run - 1))
        i += run
    return "".join(out)


def haa_bits_from_command(cmd):
    bits = []
    for ch in cmd:
        if "a" <= ch <= "z":
            bits += [0] * (ord(ch) - ord("a") + 1)
        elif "A" <= ch <= "Z":
            bits += [1] * (ord(ch) - ord("A") + 1)
        else:
            raise ValueError(ch)
    return bits


def broadlink_units(hexcode: str):
    """Broadlink IR packet -> list of durations in Broadlink units (mark first)."""
    data = bytes.fromhex(hexcode)
    if data[0] != 0x26:
        raise ValueError("not an IR packet (byte 0 != 0x26)")
    end = min(4 + data[2] + 256 * data[3], len(data))
    out, i = [], 4
    while i < end:
        v = data[i]
        i += 1
        if v == 0:
            v = 256 * data[i] + data[i + 1]
            i += 2
        out.append(v)
    return {"repeat_byte": data[1], "payload_len": end - 4, "units": out}


def split_frames(units):
    """Split on spaces longer than 5 ms-ish (>150 units) at odd (space) indices."""
    frames, cur = [], []
    for idx, v in enumerate(units):
        cur.append(v)
        if idx % 2 == 1 and v > 150:
            frames.append({"pulses": cur[:-1], "gap_after_units": v})
            cur = []
    tail = cur
    return frames, tail


def classify_frame(pulses):
    """Return header (mark, space), bit list, per-bit timings, footer mark."""
    hdr = (pulses[0], pulses[1])
    body = pulses[2:]
    if len(body) % 2 != 1:
        raise ValueError("expected bit pairs followed by a single footer mark")
    footer = body[-1]
    bits, b0, b1 = [], [], []
    for m, s in zip(body[0:-1:2], body[1:-1:2]):
        if s < 25:
            bits.append(0); b0.append((m, s))
        elif s < 60:
            bits.append(1); b1.append((m, s))
        else:
            raise ValueError(f"unexpected space {s}")
    return hdr, bits, b0, b1, footer


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=str(HERE / "config.json"))
    ap.add_argument("--tick", type=float, default=30.45,
                    help="us per Broadlink unit. 8192/269 = 30.45 per protocol.md; "
                         "python-broadlink's 32.84 is ~7%% too long "
                         "(mjg59/python-broadlink issue #839, PR #841, hardware-verified)")
    ap.add_argument("--out", default=str(HERE / "ir_codes.json"))
    args = ap.parse_args()
    T = args.tick

    cfg = json.loads(Path(args.config).read_text(encoding="utf-8"))
    plat = next(p for p in cfg["platforms"] if p.get("platform") == "BroadlinkRM")
    accs = {a["name"]: a for a in plat["accessories"]}
    codes = {f"fan.{k}": v for k, v in accs["Fan"]["data"].items()}
    light = accs["Light"]["data"]
    codes["light.toggle"] = light["on"][0]["data"]
    assert light["on"][0]["data"] == light["off"][0]["data"], "light on/off differ"

    decoded, all_hdr, all_b0, all_b1, all_ft, all_gaps = {}, [], [], [], [], []
    for name, hx in codes.items():
        bl = broadlink_units(hx)
        frames, tail = split_frames(bl["units"])
        fr = []
        for f in frames:
            hdr, bits, b0, b1, ft = classify_frame(f["pulses"])
            all_hdr.append(hdr); all_b0 += b0; all_b1 += b1; all_ft.append(ft)
            all_gaps.append(f["gap_after_units"])
            fr.append({"bits": bits, "pulses_units": f["pulses"],
                       "gap_after_units": f["gap_after_units"]})
        decoded[name] = {"repeat_byte": bl["repeat_byte"], "payload_len": bl["payload_len"],
                         "frames": fr, "trailing_units": tail}

    med = lambda xs: statistics.median(xs) * T
    timing_us = {
        "header_mark": med([h[0] for h in all_hdr]), "header_space": med([h[1] for h in all_hdr]),
        "bit0_mark": med([m for m, _ in all_b0]), "bit0_space": med([s for _, s in all_b0]),
        "bit1_mark": med([m for m, _ in all_b1]), "bit1_space": med([s for _, s in all_b1]),
        "footer_mark": med(all_ft), "frame_gap": med(all_gaps),
    }
    p = "".join(haa_encode_us(timing_us[k]) for k in
                ("header_mark", "header_space", "bit0_mark", "bit0_space",
                 "bit1_mark", "bit1_space", "footer_mark"))
    haa_t = {k: haa_decode_us(p[i:i + 2]) for i, k in enumerate(
        ("header_mark", "header_space", "bit0_mark", "bit0_space",
         "bit1_mark", "bit1_space", "footer_mark")) for i in [2 * i]}

    # Round-trip test: HAA p + c -> us timeline vs Broadlink us timeline, per frame.
    report, haa_codes, worst = {}, {}, 0.0
    for name, d in decoded.items():
        f0 = d["frames"][0]["bits"]
        same = all(f["bits"] == f0 for f in d["frames"])
        cmd = haa_command_from_bits(f0)
        assert haa_bits_from_command(cmd) == f0
        rt = [haa_t["header_mark"], haa_t["header_space"]]
        for b in f0:
            rt += [haa_t["bit1_mark"], haa_t["bit1_space"]] if b else [haa_t["bit0_mark"], haa_t["bit0_space"]]
        rt.append(haa_t["footer_mark"])
        devs = []
        for f in d["frames"]:
            orig = [u * T for u in f["pulses_units"]]
            assert len(orig) == len(rt)
            devs += [abs(a - b) / b for a, b in zip(rt, orig)]
        worst = max(worst, max(devs))
        haa_codes[name] = cmd
        report[name] = {"frames": len(d["frames"]), "frames_identical": same,
                        "bits": len(f0), "bitstring": "".join(map(str, f0)),
                        "max_rel_dev": round(max(devs), 3),
                        "gaps_ms": [round(f["gap_after_units"] * T / 1000, 1) for f in d["frames"]]}

    # Which bits differ between codes (spot light/state bits; check 90 vs 100).
    ref = report["fan.on"]["bitstring"]
    for name, r in report.items():
        r["bits_differing_from_fan.on"] = [i for i, (a, b) in enumerate(zip(ref, r["bitstring"])) if a != b]

    out = {
        "tick_us": T,
        "measured_timing_us": {k: round(v, 1) for k, v in timing_us.items()},
        "haa_protocol_p": p,
        "haa_protocol_decoded_us": haa_t,
        "haa_commands": haa_codes,
        "round_trip_worst_rel_dev": round(worst, 3),
        "fanSpeed90_equals_fanSpeed100": codes["fan.fanSpeed90"] == codes["fan.fanSpeed100"],
        "codes": report,
        "decoded_units": decoded,
    }
    Path(args.out).write_text(json.dumps(out, indent=1), encoding="utf-8")
    print(json.dumps({k: v for k, v in out.items() if k not in ("decoded_units", "codes")}, indent=1))
    for n, r in report.items():
        print(f"{n:16} frames={r['frames']} same={r['frames_identical']} bits={r['bits']} "
              f"dev={r['max_rel_dev']} gaps_ms={r['gaps_ms']} diff_vs_on={r['bits_differing_from_fan.on']}")
    if worst > 0.25:
        sys.exit("round-trip deviation above 25%")


if __name__ == "__main__":
    main()
