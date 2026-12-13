"""BLE advertisement scanner for verifying the CBU-TH sensor is on air.
Usage: python blescan.py [timeout_seconds]
Prints every advertiser seen; highlights BTHome (UUID fcd2) / CBU-TH.
"""
import asyncio
import sys

from bleak import BleakScanner

TIMEOUT = int(sys.argv[1]) if len(sys.argv) > 1 else 24


async def main():
    devs = await BleakScanner.discover(timeout=TIMEOUT, return_adv=True)
    print(f"--- {len(devs)} advertisers seen in {TIMEOUT}s ---")
    ours_found = False
    for addr, (dev, adv) in sorted(devs.items()):
        name = adv.local_name or ""
        svc = adv.service_data or {}
        mfg = adv.manufacturer_data or {}
        flag = ""
        keydump = " ".join(svc.keys()).lower()
        if "cbu-th" in name.lower() or "fcd2" in keydump or "181c" in keydump:
            flag = "   <<<<<< CBU-TH (ours!)"
            ours_found = True
        print(f"{addr}  rssi={adv.rssi:>5}  name='{name}'  "
              f"svc={[str(k)[:8] for k in svc.keys()]}  mfg={len(mfg)}{flag}")
        if flag:
            for k, v in svc.items():
                print(f"    service_data {k}: {bytes(v).hex(' ')}")
    print("RESULT:", "CBU-TH SEEN ON AIR" if ours_found else "CBU-TH NOT SEEN")


asyncio.run(main())
