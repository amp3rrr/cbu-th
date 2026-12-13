"""Parse Beken TLV calibration items from a full BK72xx flash dump.

Looks for the 'TLV\\0' magic (0x00564c54) and walks {u32 type, u32 len} items,
printing the TX power tables (incl. the BLE table) in hex.
"""
import struct
import sys

if len(sys.argv) < 2:
    print("usage: python parse_cal.py <full-flash-dump.bin>")
    sys.exit(1)
path = sys.argv[1]
data = open(path, "rb").read()
print(f"image: {path} ({len(data)} bytes)")

MAGIC = 0x00564C54
END = 0xEEEEEEEE

offs = []
i = data.find(struct.pack("<I", MAGIC))
while i != -1:
    offs.append(i)
    i = data.find(struct.pack("<I", MAGIC), i + 1)
print("magic offsets:", [hex(o) for o in offs])

NAMES = {
    0x22222201: "TXPWR_ENABLE",
    0x22222202: "TXPWR_TAB_B",
    0x22222203: "TXPWR_TAB_G",
    0x22222204: "TXPWR_TAB_N",
    0x22222205: "TXPWR_TAB_DIF_GN20",
    0x22222206: "TXPWR_TAB_DIF_GN40(?)",  # enum order guard
    0x22222207: "TXPWR_TAB_BLE(?)",
    0x22222208: "TXPWR_TAB_CALI_STATUS",
    0x22222209: "TXPWR_TAB_N20",
    0x11111101: "TXID_ID",
    0x11111102: "TXID_MAC",
    0x11111103: "TXID_THERMAL",
    0x11111104: "TXID_CHANNEL",
    0x11111105: "TXID_XTAL",
    0x11111106: "TXID_ADC",
    0x11111107: "TXID_LPFCAP",
}

for base in offs:
    # Try: header {magic, total_len} then items {type, len, data...}
    total_len = struct.unpack_from("<I", data, base + 4)[0]
    print(f"\n===== TLV @ {hex(base)}, header len field = {total_len} =====")
    if not (0 < total_len <= len(data) - base):
        print("  (implausible header len; showing raw 64 bytes)")
        print("  " + data[base:base + 64].hex(" "))
        continue
    pos = base + 8
    end = base + 8 + total_len
    while pos + 8 <= min(end, len(data)):
        typ, ln = struct.unpack_from("<II", data, pos)
        if typ == END:
            print(f"  @+{pos - base:#x}: END")
            break
        if ln > 1024 or pos + 8 + ln > len(data):
            print(f"  @+{pos - base:#x}: bad item type={typ:#x} len={ln}; stop")
            break
        payload = data[pos + 8:pos + 8 + ln]
        name = NAMES.get(typ, "")
        preview = payload.hex(" ")
        if ln > 48:
            preview = preview[:143] + " ..."
        print(f"  @+{pos - base:#x}: type={typ:#010x} len={ln:<4} {name:<26} {preview}")
        # Recurse into container blocks (TXID / TXPWR / CALI_MAIN): nested {type,len,data}
        if typ in (0x11111100, 0x22222200, 0x33333300, 0x44444400):
            ipos = 0
            while ipos + 8 <= ln:
                itype, ilen = struct.unpack_from("<II", payload, ipos)
                if ilen > 512 or ipos + 8 + ilen > ln:
                    break
                idata = payload[ipos + 8:ipos + 8 + ilen]
                iname = NAMES.get(itype, "")
                if itype == 0x22222207:
                    iname = "TXPWR_TAB_BLE  <<<<<<"
                print(f"      +{ipos:#x}: type={itype:#010x} len={ilen:<4} {iname:<22} {idata.hex(' ')}")
                ipos += 8 + ilen
        pos += 8 + ln
