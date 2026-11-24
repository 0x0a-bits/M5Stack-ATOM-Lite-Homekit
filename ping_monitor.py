"""Ping the ATOM every 0.5 s and log each outage (start, end, length) to a file.

Detects Wi-Fi drops without relying on HAA's own logging.
Usage: python ping_monitor.py <ip> <out_file> [seconds]
"""
import subprocess
import sys
import time

IP, OUT = sys.argv[1], sys.argv[2]
SECS = float(sys.argv[3]) if len(sys.argv) > 3 else 1800
stop = time.time() + SECS
down_since = None
with open(OUT, "a", encoding="utf-8") as f:
    f.write(f"{time.strftime('%H:%M:%S')} monitor start {IP}\n")
    f.flush()
    while time.time() < stop:
        ok = subprocess.run(["ping", "-n", "1", "-w", "800", IP],
                            capture_output=True, text=True).stdout.count("TTL=") > 0
        now = time.time()
        if not ok and down_since is None:
            down_since = now
            f.write(f"{time.strftime('%H:%M:%S')} DOWN\n")
        elif ok and down_since is not None:
            f.write(f"{time.strftime('%H:%M:%S')} UP after {now - down_since:.1f}s\n")
            down_since = None
        f.flush()
        time.sleep(0.5)
    f.write(f"{time.strftime('%H:%M:%S')} monitor end\n")
