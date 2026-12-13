"""Correlated serial + BLE-air logger.

Prints timestamped lines from the device UART and from every BLE
advertisement heard by the PC, on one shared timeline - handy for A/B tests
(e.g. advertising with vs without the WiFi radio primed) during bring-up.

Usage: python diag.py [seconds] [port]      (port default: COM3)
Requires: pyserial, bleak
"""
import asyncio
import sys
import threading
import time

import serial
from bleak import BleakScanner

# Bootloader garbage bytes can contain surrogates the cp1250 console can't
# encode -> the print() used to kill the serial thread. Keep it alive:
sys.stdout.reconfigure(encoding="utf-8", errors="replace")

SECONDS = int(sys.argv[1]) if len(sys.argv) > 1 else 28
PORT = sys.argv[2] if len(sys.argv) > 2 else "COM3"

t0 = time.monotonic()
lock = threading.Lock()


def emit(tag, text):
    ts = time.monotonic() - t0
    with lock:
        print(f"[{ts:6.1f}] {tag} {text}", flush=True)


def serial_thread():
    try:
        ser = serial.Serial(PORT, 115200, timeout=0.3)
        ser.dtr = False  # avoid disturbing the device link
        ser.rts = False
    except Exception as e:
        emit("SER!", f"open failed: {e}")
        return
    emit("SER", f"(port {PORT} open)")
    buf = b""
    while time.monotonic() - t0 < SECONDS:
        try:
            data = ser.read(256)
        except Exception as e:
            emit("SER!", f"read error: {e}")
            break
        if not data:
            continue
        buf += data
        while b"\n" in buf:
            line, _, buf = buf.partition(b"\n")
            text = line.decode("utf-8", "replace").strip()
            if text:
                emit("SER", text)
    try:
        ser.close()
    except Exception:
        pass


counters = {"ours": 0}
_last_ours = [0.0]


def ble_cb(device, adv):
    name = adv.local_name or ""
    ours = "cbu-th" in name.lower() or any(
        "fcd2" in str(k).lower() for k in (adv.service_data or {})
    )
    if not ours:
        return  # keep the timeline compact: only OUR advertisements
    counters["ours"] += 1
    now = time.monotonic()
    if now - _last_ours[0] < 0.4:
        return  # rate-limit the flood to ~2 lines/s
    _last_ours[0] = now
    emit("BLE", f"{device.address} rssi={adv.rssi} name='{name}'  <<<<<= CBU-TH")


async def main():
    th = threading.Thread(target=serial_thread, daemon=True)
    th.start()
    scanner = BleakScanner(detection_callback=ble_cb)
    await scanner.start()
    await asyncio.sleep(SECONDS)
    await scanner.stop()
    th.join(timeout=2)
    print(f"--- diag done ({SECONDS}s), total CBU-TH packets: {counters['ours']} ---")


asyncio.run(main())
