"""Record HAA log output from USB serial (COM5) and network log (UDP 45678) to one file.

HAA wiki: network log is viewed with `nc -kulnw0 45678`; UART0 is 115200 baud.
Usage: python capture_logger.py <out_file> [seconds]
"""
import socket
import sys
import threading
import time

import serial

OUT, SECS = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 1800
lock = threading.Lock()
out = open(OUT, "ab")
stop = time.time() + SECS


def write(tag, data):
    with lock:
        out.write(f"\n[{time.strftime('%H:%M:%S')} {tag}] ".encode() + data)
        out.flush()


def serial_loop():
    # Reopen on any error (e.g. the ATOM was replugged) instead of dying silently.
    s = None
    while time.time() < stop:
        try:
            if s is None:
                s = serial.Serial()
                s.port, s.baudrate, s.timeout, s.dtr, s.rts = "COM5", 115200, 0.5, False, False
                s.open()
                write("uart-open", b"COM5 opened")
            d = s.read(4096)
            if d:
                write("uart", d)
        except Exception as e:  # noqa: BLE001 - keep logging whatever happens
            write("uart-error", repr(e).encode())
            try:
                s and s.close()
            except Exception:  # noqa: BLE001
                pass
            s = None
            time.sleep(1)


def udp_loop():
    u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    u.bind(("0.0.0.0", 45678))
    u.settimeout(0.5)
    while time.time() < stop:
        try:
            d, addr = u.recvfrom(8192)
            write(f"net {addr[0]}", d)
        except socket.timeout:
            pass


threads = [threading.Thread(target=f, daemon=True) for f in (serial_loop, udp_loop)]
for t in threads:
    t.start()
while time.time() < stop and any(t.is_alive() for t in threads):
    time.sleep(1)
