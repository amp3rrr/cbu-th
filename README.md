# cbu-th

BTHome (BLE) firmware for the Tuya "CBU" temperature & humidity sensor
(Beken BK7231N + CHT8310). No cloud, no WiFi in normal operation, months of
battery life on two AAA cells - and firmware updates go over its own WiFi
AP when you hold the button.

Stock life of these sensors is 1-2 months (they keep a WiFi cloud session
alive). This firmware broadcasts BTHome v2 over BLE every hour and whenever
the temperature moves, uses the CHT8310's hardware ALERT pin as a deep-sleep
wake source, and serves a small web panel (TX power, poll interval, alert
hysteresis, temperature offset, BLE name, ...) with a 24 h history graph.

## Features

- BTHome v2 (UUID 0xFCD2): temperature, humidity, battery % and voltage.
  Home Assistant auto-discovers it via any BLE proxy / ESP32.
- Wake-on-temperature-change: the sensor pulls its ALERT line when the
  reading deviates from the last reported value by a configurable amount
  (default 0.5 C); an RTC timer is the hourly refresh / safety fallback.
- ~19 uA average measured, ~10-12 months per AAA pair (hourly refresh plus
  winter-rated alert wakes). Energizer L91 lithium AAAs: 2+ years. The full
  power-budget story is in NOTES.md.
- OTA updates without a serial adapter: hold the pair button 5 s, join the
  open `CBU-TH-OTA` network, the captive portal pops the page, upload a
  .uf2. The LED reports upload progress, accept and even post-reboot
  apply-confirmation.
- Web panel settings (persist in flash, survive OTA): BLE TX power, polling
  interval, alert hysteresis, temperature offset, BLE name, LED on/off,
  sensor conversion rate, advertising window; plus live readings, battery
  telemetry, a calibration smoke-test and a 24 h temperature/humidity chart.
- One heavily-commented C++ file (src/main.cpp) written against real
  measurements; the development log (NOTES.md) keeps every fix and dead end.

## Hardware

Tuya TH01/TH08-family sensor, 2xAAA, no display (PCB_576P1-V1.x):

| what | where |
|---|---|
| MCU | CBU module = Beken BK7231N, BLE 5.1, 2 MiB flash |
| Sensor | Sensylink CHT8310 (I2C 0x40), ALERT output on P7 |
| I2C | SDA = P22, SCL = P20 (bit-banged) |
| Status LED | GPIO16, active-low |
| Pair button | P14 |
| Battery ADC | P23, 2:1 divider |
| UART | TX = GPIO11, RX = GPIO10 (PCB pads; needed once) |

Other BK7231N boards with this sensor should port with pin changes - every
pin and timing is a `CFG_*` define (see src/main.cpp and platformio.ini).

## Building

```sh
pio run        # PlatformIO; output: .pio/build/cbu-th/firmware.uf2
```

Build requirements that matter (pinned in platformio.ini):
- LibreTiny platform >= 1.14.0 (BLE bond-partition fix, libretiny#408)
- framework-beken-bdk **3.0.78** - the newer tags either drop or break the
  BLE app layer on this chip (3.0.70 has no BLE app layer at all)
- `CFG_SUPPORT_BLE=1` is injected through a `sys_config.h` overlay header

## First flash (UART, one time only)

The stock firmware cannot be replaced over the air; you need UART once:

1. Open the sensor and find the UART1 pads (TX = GPIO11, RX = GPIO10) plus
   GND and 3V3.
2. **Dump the full stock flash first** (ltchiptool). The BK7231N has a ROM
   download mode, so with UART attached the chip is always recoverable -
   but keep that backup anyway.
3. Wire a 3.3 V USB-serial adapter (the flasher resets the chip by itself,
   so TX/RX/GND + a solid 3.3 V supply is enough). Make sure the supply is
   *stiff*: WLAN TX bursts pull hundreds of mA and a brownout mid-session
   looks exactly like a firmware crash (that cost me a full day of
   "debugging" - see NOTES.md).
4. Flash `.pio/build/cbu-th/firmware.uf2` with ltchiptool. UART is not
   needed again afterwards - keep it or desolder it.

## Updating over the air

Hold the button ~5 s. The LED ticks once per second while you hold; when it
switches to fast flashing, release. The device then hosts the open WiFi
`CBU-TH-OTA` and a web page (phones pop the captive-portal sheet; or open
http://192.168.4.1/). Pick a `.uf2` and upload. From a PC, use
`tools/ota-upload.ps1` instead (joins the AP, uploads, and restores your
WiFi if you pass `-HomeSSID`).

The LED narrates everything:

| LED | meaning |
|---|---|
| 1 Hz ticks while holding | counting the 5 s hold |
| fast flashing (~5 Hz) | ready - release the button |
| 3 slow blinks on release | acknowledged, AP starting |
| fades out when released early | not OTA - just a normal report cycle |
| ~20 Hz flicker during upload | receiving |
| 5 slow blinks | accepted, rebooting |
| 3 slow blinks (instead of 5) | rejected |
| 5 slow blinks right after reboot | new firmware is running (apply confirmed) |
| single short blink after a wake | BTHome packet transmitted |
| three fast flashes after a wake | send failed (or sensor read failed) |

## Battery math (measured)

| scenario | life on 2xAAA (~1000 mAh) |
|---|---|
| hourly refresh only | ~12+ months |
| + alert wakes, +-0.5 C winter | ~10 months |
| max BLE TX (idx 79) vs factory | ~1 month less (PA adds ~10 mA during the ~2 s awake window) |
| L91 lithium AAA (~2900 mAh) | 2+ years |

## Web panel

While in OTA mode, http://192.168.4.1/ offers:

- live readings: temperature, humidity, battery raw/mV/%, heap, uptime,
  active TX index, RF calibration health, firmware build stamp, MAC
- settings (persisted in flash, survive OTA): BLE TX power (0-79, 0 =
  factory calibration), poll interval (60 s .. 24 h), alert hysteresis
  (0.2 .. 5.0 C), temperature offset (+-5 C), BLE name, LED wake blinks
  on/off (the button/OTA feedback always shows), conversion rate
  (120 s .. 125 ms), advertising window (200 .. 5000 ms),
  plus "Reboot now" and "Reset settings"
- a 24 h temperature/humidity chart from the on-device flash log

Scriptable endpoints: `/config` (JSON), `/config?tx=&sleep=&hyst=&toff=&led=&adv=&rate=&name=`
(save), `/diag`, `/history`, `/reboot`, `/reset`.

## Repository layout

    src/main.cpp     the firmware (single file, CFG_* defines on top)
    platformio.ini   build config + compile-time defaults
    NOTES.md         development log: measurements, fixes, dead ends
    tools/           diagnostics + helpers
      diag.py            UART + BLE scanner (bring-up / troubleshooting)
      blescan.py         quick BLE advertisement scanner
      ota-upload.ps1     PC-side OTA uploader (joins the device AP)
      ota_ap_profile.xml Windows WiFi profile for the device AP
      parse_cal.py       Beken RF calibration TLV parser (for stock dumps)

## Credits and references

- [LibreTiny](https://docs.libretiny.eu/) - BK72xx Arduino core + platform
- Beken BDK (BLE 5.1 stack, bundled by the platform)
- [BTHome v2](https://bthome.io/format/) - the BLE advertisement format
- ESPHome's `bk72xx_ble` component - the BLE bring-up pattern this code
  follows (with the BDK details filled in from on-hardware testing)
- Home Assistant forum topic 1038558 and the elektroda/OpenBeken threads on
  the CBU / CHT8310 - pin maps and the CHT alert-wake pattern
- Sensylink CHT8310 datasheet (referenced, not redistributed here)

## Disclaimer

Hobby project - flashing custom firmware voids warranties and you can brick
things (BK7231N UART recovery is solid though). Mind your power supply, your
batteries and your local radio regulations when raising TX power.

MIT licensed.
