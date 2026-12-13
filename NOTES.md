# cbu-th development log

Running log of building BTHome BLE firmware for the Tuya CBU (BK7231N) +
CHT8310 temp/humidity sensor. Roughly chronological, newest sections near
the top; dead ends kept in on purpose (they are half the map).

Project overview, usage and instructions: see README.md.

Final state (everything verified on a real PCB_576P1-V1.x board):
| Item        | Value                                                  |
|-------------|--------------------------------------------------------|
| MCU         | CBU module = Beken BK7231N (BLE 5.1, 2 MiB flash)      |
| Sensor      | Sensylink CHT8310, I2C 0x40, ALERT line on P7          |
| I2C         | SDA = P22, SCL = P20 (bit-banged, open-drain style)    |
| Status LED  | GPIO16, ACTIVE-LOW (verified)                          |
| Button      | P14: hold 5 s = OTA mode, short press = report now     |
| Battery ADC | P23, divider 2:1, 2.2 V = 0 %, 3.2 V = 100 %           |
| Sleep       | ~19 uA average measured on 2xAAA (chip floor ~7-10 uA) |
| BLE TX      | factory cal idx ~19; firmware default idx 79 (max)     |

Battery: ~10-12 months per AAA pair at 1 h refresh + +-0.5 C alert wakes;
L91 lithium AAAs push it past 2 years.

## CHT8310 protocol (used in src/main.cpp)
- One-shot: write reg `0x03` = {0x48,0x80} (shutdown + low-power), then reg
  `0x0F` = {0x00,0x00} (trigger), wait ~30 ms.
- Read reg `0x00` (2 B): temp = (int16 >> 3) x 0.03125 C.
- Read reg `0x01` (2 B): hum = ((raw & 0x7FFF) / 32768) x 100 %.
- ID reg `0xFE`: 0x8215 = CHT8310.

## BTHome v2
- Service data UUID **0xFCD2** (LE on air: `D2 FC`) - NOT 0x181C.
- Device info byte `0x40` (v2, unencrypted, periodic).
- Objects used (emitted in ascending object-id order): `0x01` battery %,
  `0x02` temp int16 0.01 C, `0x03` hum u16 0.01 %,
  `0x0C` voltage u16 0.001 V.
- HA auto-discovers; needs a BLE proxy (ESP32) in range.

## Build notes
`pio run` (PlatformIO 6.1.18). Key build facts (verified in sources):
- LibreTiny >= v1.14.0 (BLE bond partition fix, libretiny#408)
- framework-beken-bdk **3.0.78** (default 3.0.33 is unsafe w/ BLE;
  3.0.70 lacks the BLE app layer entirely)
- BLE enabled via `custom_options.sys_config#h` -> `CFG_SUPPORT_BLE=1`
  (string of K=V lines - parsed by builder/utils/config.py + env.py)

## First flash (UART, one time only; afterwards use the built-in OTA)
1. Open the device, locate UART1 (TX1/RX1 = GPIO11/GPIO10) + CEN + GND.
2. **Dump the stock firmware first** (ltchiptool; BK7231N has a ROM download
   mode, so UART flashing cannot brick it).
3. CBU images are usually encrypted: extract/obtain the device key
   (ltchiptool / tuya-cloudcutter tooling; elektroda/OpenBeken threads for
   this exact board may already have it).
4. `pio run` -> flash `.pio/build/cbu-th/firmware.uf2` via ltchiptool GUI.

## Status - FIRMWARE COMPLETE, builds clean (2026-12-12)

### Build (verified on PlatformIO 6.1.18, LibreTiny 1.14.0, BDK 3.0.78)
    pio run          # from this directory
    RAM:   16.5% (43,384 / 262,144 bytes)
    Flash: 32.8% (354,860 / 1,083,136 bytes)
    -> .pio/build/cbu-th/firmware.uf2   (+ raw_firmware.bin, image_*.ota.rbl/.ug.bin)

Verified during the build: BDK 3.0.78 resolved via `custom_versions.beken-bdk`,
`CFG_SUPPORT_BLE=1` injected through the `custom_options.sys_config#h` overlay
header, the whole `bdk_ble_5_1` app layer + `platform/7231n` RF glue compiled,
and all BLE symbols (`ble_entry`, `bk_ble_adv_start`, ...) linked.

### Roadmap
- [x] Project scaffold; CHT8310 read; battery read; deep-sleep loop; BTHome v2
      payload builder (UUID 0xFCD2, devinfo 0x40)
- [x] Pinout + protocol from community teardowns (I2C P22/P20, LED P16, ADC P23)
- [x] BDK BLE advertising: `ble_set_notice_cb()` + `ble_entry()` +
      `bk_ble_adv_start(idx, &adv_param, cb)` - 20 ms adv interval, all three
      channels, 1.2 s burst per wake, stop, then deep sleep. WiFi never started.
- [ ] Hardware: dump stock fw -> flash -> bench (boot time, awake current,
      sleep current) -> tune CFG_SLEEP_SECONDS / CFG_ADV_MS
- [ ] Calibrate battery (CFG_BAT_MV_PER_LSB) against a multimeter
- [ ] Optional: wake button P14, LED patterns, BTHome packet id

## First hardware flash findings (2026-12-12)
- Device runs our firmware; boot log (Beken log UART): bootloader
  "OSK Rev F-3.0.51" -> "BLE Rev B5-3.0.78-P0" -> stack init -> BLE_STACK_OK.
- BUG (fixed): advertising never started because GAPM_SET_SCAN_RSP_DATA was
  rejected with 0x43 GAP_ERR_COMMAND_DISALLOWED. Two causes, both fixed:
  1. advance activity created with prop = 0 (non-scannable) - the SET_SCAN_RSP
     step is only allowed for scannable activities; Beken's own helper
     (ble_ui.c bk_ble_create_advertising) uses
     prop = (1<<ADV_PROP_SCANNABLE_POS)|(1<<ADV_PROP_CONNECTABLE_POS) = 0x03.
  2. scan response payload was empty; now carries the device name.
- Startup order: the BDK brings the BLE controller up at chip boot whenever
  BLE is compiled in; our ble_entry() performs the GAPM app-layer session
  (RESET -> SET_DEV_CONFIG -> GEN_RAND_NB -> BLE_STACK_OK), then advertising.
- LED signatures per wake: 2 = woke; 3 = adv OK; 8 = adv failed;
  6 (implied by rsp-rejected path logging) - watch 3 slow blinks as success.
- bk_printf() now mirrors key status lines onto the SDK log UART (same stream
  as "gapm_cmp_evt"), independent of LibreTiny Serial/UART defaults.
- Freshly-downloaded copies of the flash/efuse dumps were mangled in transit
  (EF BF BD UTF-8 replacement bytes) - keep the on-disk originals from
  ltchiptool as the real backups.

## Second flash (2026-12-12, prop fix) - ADVERTISING WORKS
- Full GAPM chain all status 0: 0xA0 create, 0xA9 set-adv-data, 0xAA
  set-scan-rsp, **0xA4 GAPM_START_ACTIVITY** -> advertising live for the
  1.2 s window, then 0xA5 stop / 0xA7 delete on our stop path.
- Chain-callback semantics (app_ble.c: app_ble_next_operation): the app
  layer reports the CHAIN cmd (7 = BLE_INIT_ADV, 8 = BLE_DEINIT_ADV) with
  the final status; param->cmd_idx = activity index. Verdict logic fixed.
- Deep sleep verified: reboot reason 2 = REBOOT_REASON_POWER (first boot),
  reason 9 = REBOOT_REASON_SLEEP_RTC on the follow-up wake (lt_device.h).
- LED: board LED is ACTIVE-HIGH (was lit constantly with ACTIVE_LOW=1).
  platformio.ini now defaults CFG_LED_ACTIVE_LOW=0.
- Power (measured): stock fw 5-6 mA idle / >200 mA boot / 100-120 mA
  WiFi handshake; ours ~46 mA while awake (~4 s per wake incl. 1.2 s adv
  window; extra setup delay removed since). Duty-cycle table in
  platformio.ini -> pick CFG_SLEEP_SECONDS for the target battery life.
- Next: confirm HA discovery; trim CFG_ADV_MS if desired; raise sleep
  interval; re-measure the sleep-gap current (expect tens of uA) and the
  awake current after the LED fix.

## Root cause of the dead I2C found (2026-12-12, third probe)
- BTHome broadcast + reception CONFIRMED on air (the BTHome app decoded the
  device). Battery voltage reads correctly on battery power (bench readings
  are misleading because the bench supply bypasses the battery divider rail).
- Multimeter: CHT8310 SDA=P22, SCL=P20, AD0=GND, ALERT->P7 via 10k.
  CBU soldered pads: P8, P9, P14, P15, P16, P20, P22, ADC(P23), TX1/RX1, TX2.
- Probe v1 showed "idle high" on unrelated pins and a bogus 0x08 ACK while the
  real bus never ACKed anything -> LibreTiny's OUTPUT_OPENDRAIN on BK72xx sets
  GMODE_SET_HIGH_IMPENDANCE, but digitalWrite() -> gpio_output() re-drives the
  pin regardless: our "released" SDA was actually driven HIGH push-pull, so
  the MCU always read its own HIGH in every ACK slot. No sensor could ever
  answer, on any pins or gate configuration.
- FIX: software open-drain toggle - INPUT_PULLUP to release, OUTPUT+LOW to
  drive (works on any pin mode implementation). Probe candidates reduced to
  the genuinely soldered pads: P8, P9, P14, P15 (P14 also suspected button).
## FINAL POWER TUNING (2026-12-13)
- Measured: advertising window draws ~59-63 mA even with the WiFi radio OFF -
  that is the REAL BLE radio working (the earlier "30 mA" era had a dead RF).
  The WiFiOFF prime changed nothing because WiFi was never the consumer.
- Fix: advertising interval was 0x20 (20 ms, protocol minimum, ~50 pkt/s!).
  Now 0x80 (80 ms) + 1.2 s window = ~15 packets/wake, ~4x less radio energy.
  Verified on air post-change (CBU-TH heard every window).
- Per-wake energy budget: boot+prime ~1.5 s @ ~50 mA + window 1.2 s @ ~60 mA
  + sleep 46-50 uA. Rough life on 2xAAA (~1000 mAh):
  300 s -> ~2.5 months | 900 s -> ~6 months | 1800 s -> ~10-12 months.
- Optional future trims: one-time prime via flash flag (latch survives
  reboots), LED off (CFG_PIN_LED=-1).

## FINAL ARCHITECTURE (2026-12-13) - minimal WiFi bring-up + pure BLE
- A/B test (diag.py, correlated serial+air timeline) PROVED: on this SDK the
  BLE RF only radiates after the WiFi subsystem is initialized. Advertise-with-
  WiFi: 260-262 packets heard on air per 8 s window. Advertise-without: 0
  packets across 6 independent attempts. The shared front-end/coex layer gates
  BLE on the WiFi bring-up.
- Production path: `WiFi.mode(WIFI_STA); delay(300);` once per wake (~0.3 s,
  NEVER connects to any AP) + the normal BLE advertising flow. Verified on
  hardware: 260 CBU-TH packets in one window, RSSI -55..-65 dBm, sensor
  reading correct (24.9 C / 50.6 %).
- The "shot battery" incident was a second, separate issue (weak cell cannot
  source TX bursts -> brownouts/reason-2 resets while host logs looked fine).

## RESOLVED 2026-12-13 - it was the battery
- Symptom era: controller reported successful advertising; PC scans (two
  independent runs) saw a dozen nearby BLE devices but never CBU-TH; the
  device's own RX test heard 0 advertisements. Looked like dead RF.
- The "brand new" AAA pair was SHOT: incapable of sourcing RF TX current
  bursts. Every "radio dead" observation, plus the WiFi bring-up resets
  (reboot reason 2 = POWER), traced back to the weak supply.
- With a good battery (and the same firmware): PC scan sees CBU-TH at
  -56 dBm; the on-device scanner hears 44 advertisers; WiFi scan finds 4 APs.
  ("0 ours" in the RX test is normal - controllers don't report their own
  transmissions to their own scanner.)
- Lesson: on-air failures with healthy host logs on these chips -> suspect
  power delivery FIRST (burst current!), then firmware.

- SLEEP UNIT BUG (found later the same day via a timestamped COM24 capture):
  the device never actually slept - lt_deep_sleep_config_timer() takes
  MILLISECONDS (cores/beken-72xx/base/api/lt_sleep.c:
  "uint32_t sleep_duration_ms"), but seconds were passed, so it slept 30-60 ms
  and rebooted continuously at ~46 mA since the very first flash. Fixed with
  "* 1000u". (This also explains why early builds' LEDs looked "always on".)

## Datasheet findings (BK7231U v0.71 + BK7238 v2.1) - 2026-12-12
The BK7231U datasheet PDF (repo root). Extracted to
`bk7231u.txt` with `extract_pdf.py` (pypdf). Sibling BK7238 V2.1 pulled from
a Cionlabs mirror -> `bk7238.pdf` / `bk7238.txt`. Family power table:

| state                | BK7231U  | BK7238     | notes                        |
|----------------------|----------|------------|------------------------------|
| shutdown (CEN=0)     | 1 uA     | 0.5 uA     | no timer wake -> unusable    |
| deep sleep (AON+RTC) | 7 uA     | 10 uA      | our mode, chip floor OK       |
| low-voltage standby  | 24 uA    | 90 uA      | clocks stopped, no BLE       |
| normal standby       | 68 uA    | ~1 mA      | MCU stopped, modem off       |
| active RX (WiFi)     | 104 mA   | 40-42 mA   | explains ~60 mA awake window |
| WiFi TX @14-17 dBm   | 200-220  | 220-270 mA | context                      |

- Measured board sleep 46-50 uA vs 7-10 uA chip floor => ~35-40 uA is board
  hardware (LDO Iq / battery divider / leakage). LDO swap (XC6206-class,
  ~1 uA Iq) or divider gating = biggest remaining hardware win.
- BLE TX power is software-programmable **-20..+20 dBm** (BK7231U 10.8).
  SDK hooks: `ble_cal_set_txpwr(idx)`, `manual_cal_get_ble_pwr_idx(ch)`,
  `manual_cal_set_dif_ble(diff)`, `manual_cal_set_dif_g_ble(ch0,19,39)`.
  Battery impact ~1% of window energy (TX duty ~1.5%) - polish only.
- Factory cal extracted from stock dump with `parse_cal.py` (TLV @0x1D0000):
  `TXPWR_TAB_BLE` = 40 bytes (0x92..0x9b, one 0x13 at idx 19), GN20/GN40
  dif = 4.
- AON logic holds 16-bit registers + 32-bit counters across all resets
  except pure power-on -> candidate storage for the one-time-prime flag
  (survives deep sleep). Verify accessibility on BK7231N before relying
  on it (LibreTiny exposes little here).
- Awake current is the modem+MCU floor, not TX bursts (see RX figures) =>
  the only real firmware lever left is TIME AWAKE: adv window length and
  skipping the per-boot WiFi prime.

## CHT8310 ALERT wake feature (2026-12-13) - build30/31
The CHT8310 datasheet is an image-only PDF.
Made it machine-readable: `cimg.py` extracts the 31 page scans, `ocr_pages.ps1`
OCRs them with the Windows built-in OCR engine into `cht8310_ocr.txt`.
(both were quick local one-off scripts - not shipped in the repo)

Datasheet facts the feature relies on (all verified in the OCR text):
- Registers: 0x02 Status (bit6 THA / bit5 TLA / bit4 HHA / bit3 HLA), 0x03
  Config (MSB 0x08 normal, |0x40 = SD shutdown; LSB = 0x80 | POL<<5 | SRC<<3 |
  FQ<<1 | 1), 0x04 Convert rate (CR[2:0]: 0=120s 1=60s 2=10s 3=5s 4=1s def
  5=500ms 6=250ms 7=125ms), 0x05/0x06 T_HL/T_LL, 0x07/0x08 H_HL/H_LL.
- ALERT is open-drain (4.7k-10k pull-up required), default active-low, default
  mode = interrupt (ATM=0): latches on violation, **released only by a STATUS
  register read** (or ARA). Evaluated once per conversion cycle.
- Average current: 2.0 uA @ 1 conv/s (T+H), 55 nA standby. No gate pin needed -
  the board keeps the sensor powered from the always-on rail.
- Cross-checked against OpenBeken's `drv_cht8305.c` `CHT_Alert` (field-proven
  on this exact board: "wakes as soon as temperature deviates"; P7 wake).

Firmware (build30/31):
- Every wake: STATUS read (releases latch) -> temp/hum read -> re-arm window
  [T-1C, T+1C] with SRC=TEMP_ONLY, FQ_2, rate 10 s -> BTHome adv -> deep sleep
  with RTC timer (safety refresh) + P7 GPIO wake (both sources armed).
- Boot reason tells the story: 8 = ALERT/GPIO wake, 9 = RTC timer; LED blinks
  3x vs 2x. Test build uses 45 s; FINAL = 3600 s.

Build30 on-air result (diag30.log): timer cycles, arming, and BTHome adv all
work (RSSI -53); **P7 idles LOW** even though sensor status is 0x00 (no alert)
-> level-triggered GPIO wake + low pin caused an instant-wake loop (~1 s
cycles). Build31 = diagnostics: GPIO wake disabled (timer-only), P7 probed as
INPUT / INPUT_PULLUP / INPUT, and read-back of every sensor register written.

Build31 findings (diag31.log): `ALERT P7 float=0 pullup=1` -> **there is no
effective external pull-up on P7** (the "10k" in the teardown notes is likely
a SERIES resistor) - floating pad reads LOW; internal pull-up is REQUIRED.
`rb cfg 08 8B` and `rb t_hl 18F8 / t_ll 16F8` -> config + thresholds land
perfectly. Convert-rate write {0x00,rate} silently ignored (reads back 00 00).

Build32 (diag32.log): INPUT_PULLUP on P7 + NO keep_floating -> `P7 level
before sleep = 1`, GPIO wake armed, clean 45 s timer cycles with no instant
loop. Convert rate lands when the value sits in the MSB byte ({rate,0x00})
-> reads back `02 00` = 10 s cadence. One single instant wake right after the
flash reboot (leftover pad state from download mode) then normal operation.

**ALERT WAKE CONFIRMED ON HARDWARE (serial capture; sensor warmed by hand).**
Signature of a genuine alert wake: off-cadence (~6-8 s after sleeping),
`status raw 40 00` (= THA latched, flags live in the HIGH byte!), `P7 pullup=0`
(sensor actively pulling the line low). Saw both directions: THA while warming
(24 -> 31.8 C), TLA later while cooling. Wake reason codes are mislabeled on
this SDK (real alert wakes report 2 or 7, NOT 8) -> only trust reason 9 (RTC).

Cascade bug found + fixed in build33: the old order (status-read -> arm) left
a ~2-10 s hole where a conversion with the OLD window re-latched ALERT while
we slept -> 3-4 instant-wake cycles. Fix: arm NEW window FIRST, then
status-read to clear the latch, then poll P7 until it physically goes high
before sleeping. Also *status now reads the HIGH byte (b[0]).

USE CASE = CAMPERVAN zone-temperature control (revealed 2026-12-13):
- Winter door openings = several-C excursions -> many more alert wakes than a
  home use case. Each alert wake costs ~0.031 mAh (2 s @ ~55 mA) regardless.
- Reactive preset: CR=5 s + FQ_1 (detection <=~5 s, sensor avg +0.4 uA) and
  delta=0.5 C (controller-grade half-degree steps; ~2x alert wake count during
  excursions = ~+0.7 mAh/day active winter). Revert delta to 1.0f to halve it.
- Winter budget on 2xAAA (~1000 mAh): sleep 0.45 + hourly wakes 0.73 +
  alert wakes ~1.5 mAh/day ~= 2.7 mAh/day -> ~12 months nominal, ~9-10 in cold
  (alkaline capacity derates 20-30% below ~10 C). Lithium AAs (Energizer L91,
  ~2900 mAh, good cold behaviour) -> 2.5-3 years. Recommend L91 for vans.

My measurement 2026-12-13 (meter locked to uA range, MAX held): sleep avg
18.7 uA, max 37.2 uA over 3 min, brief 10 s-synced dips to ~5 uA. Explanation:
the CHT8310 conversion bursts are served by the sensor's decoupling caps, so
the SUPPLY rail only sees a slow recharge/idle ripple synchronized to the
conversion cadence - not extra battery draw. Battery-relevant number = the
average (18.7 uA). (The old 46-50 uA figure was a different setup/era.)

build39 - PRODUCTION config (2026-12-13): CFG_SLEEP_SECONDS=3600 + LED
language (chosen): LED silent at boot; ONE short blink (20 ms) after a
successful transmission (adv chain OK + sensor read OK); THREE fast flashes
(3x 15/20 ms, led_error()) if anything is wrong (adv failed / sensor read
failed). No LED during the advertising window any more. This also removed the
last ~200 ms of "wasted" wake time -> ~2.0 s active per wake.

build37/38 - "faster wake" pass (2026-12-13, on request: keep the 1.2 s adv
window, just speed the process up). Measured on hardware:
- periodic wake: 2856 ms -> **2124 ms** active (-26%)
- alert wake, normal drift: same as periodic (hygiene overlapped with the adv
  window via the g_adv_started_hook + elapsed-time-compensated remainder)
- alert wake, aggressive warming transient: <=2578 ms (1.5 s release-wait cap;
  each capped cycle reports a fresh temperature anyway)
What was trimmed: WiFi-prime delays 300/200 -> 150/60 ms (VERIFIED ON AIR),
LED blinks 40/60 -> 20/25 ms, serial boot 40->15 ms, adv-stop 50->25 ms,
pre-sleep drain 80->30 ms, BLE-ready poll 20->5 ms. All tunables are CFG_*
in src/main.cpp (CFG_WIFI_PRIME_MS etc.). Adv window untouched at 1200 ms.

build35 (power-meter finding, diaglive.log): on ALERT wakes the release wait
blocked ~9.1 s because the ALERT pin only physically releases at the sensor's
NEXT conversion (10 s cadence) -> ~12 s active vs 2.85 s on periodic wakes.
Fix: the latch-clear + wait moved to AFTER advertising, and the conversion
rate is switched to 1 s for the release, then restored to 10 s before sleep.
Also: UART flush + 80 ms drain before deep sleep (the "sleep 45s" line used
to sit in the FIFO and drain at the NEXT wake, making the log timeline look
like a long active phase), plus a per-cycle "active phase total NNNN ms"
line, plus a diag.py stdout encoding fix (garbled bootloader bytes used to
kill the serial thread on the PL console).

## OTA feature + THE softAP "crash" saga (2026-12-13)
Goal: update firmware WITHOUT the UART (desolder-friendly), device-hosted.
- Mechanism: LibreTiny OTA -> `Update`/`lt_ota` writes the PlatformIO
  `firmware.uf2`'s `device:download` RBL into the Tuya OTA staging area
  (0x12A000+0xA6000) and reboots; the stock bootloader applies it. The UF2
  also carries only app+download targets (verified) - safe by construction.
- OTA mode: WiFi AP "CBU-TH-OTA" (WPA2 "cbttover") + minimal HTTP page on
  192.168.4.1; hold the pair button (P14, ~1.5 s) to enter; 600 s window;
  1 Hz LED heartbeat; a FreeRTOS stall watchdog reboots after 30 s w/o
  progress. Button also armed as a deep-sleep wake source.
- Debug odyssey: softAP appeared to "crash" (instant reboot) across BDK
  3.0.33/3.0.70/3.0.76/3.0.78, AP-only vs AP_STA, various init orders.
  Bisect build calling uap_ip_down/wlan_ap_enable/wlan_ap_reload directly
  showed the pipeline WORK (vif added, beacon configured) - then the bench
  revealed the true root cause: **a marginal 3.3 V bench stabilizer browned
  out under WLAN TX bursts (~300 mA peaks; BLE's short 60 mA bursts were
  fine)**. Not an SDK bug at all. Mid-flash "No response received" flakes
  were the same cause. FIX: solid supply + 220-470 uF bulk cap at VCC/GND.
- All crash-loop convenience hacks (flash_retry.cmd, reset_read.py,
  kvs_clear.bin) are kept in-repo; the KVS was cleared during debugging but
  that turned out unrelated.

### PRE-RELEASE REVIEW FIXES (2026-12-13, post v1.0.0 audit)
Independent review pass (9 findings, cross-checked); all applied:
- sleep_s uint16 -> uint32 (settings struct v4; older blobs -> defaults).
  A 86400 s poll interval silently truncated to 20864 s (5.8 h) before.
- BTHome object order now ascending: 0x01 batt, 0x02 temp, 0x03 hum,
  0x0C volt (per the BTHome convention; HA never cared, strict parsers do).
- OTA apply-confirmation is fingerprint-based: the 'COTA' flag now stores a
  crc32 of the OLD build's timestamp, and the next boot blinks 5x only when
  its own hash differs. A rejected image or power loss before the reboot can
  no longer fake the confirmation (earlier firmware wrote the magic only).
- "Reset settings" button: captive-portal webviews silently swallow
  confirm() (the same bug previously fixed for Reboot) -> now a two-tap
  inline confirmation, no dialogs.
- LED on/off setting now only silences WAKE blinks; the button-hold
  countdown, release prompt, upload flicker and accept/reject/confirm
  blinks bypass it (deliberate interactions stay visible).
- Temperature serial log printed "0.45" instead of "-0.45" for -1..0 C.
- Content-Length header parsing is case-insensitive (HTTP rule).
- bthome_build_adv() takes max_len and pre-checks the packet size (worst
  case with a 10-char name is exactly the 31-byte advertising limit).
- History: sector scan is a binary search (~10 reads) and the two userdata
  sectors now ping-pong (A 0x1DC000 / B 0x1DE000, generation headers) - a
  rollover erases only the OLDER generation, so the 24 h window survives.
- Captive-portal DNS + 302 use the real page IP (g_ota_ip, set from AP or
  STA) - fixes the redirect target if the STA fallback is ever used.
Cleanup: stale header/divider/AP-TRY comments corrected; removed
ota_log_candidate_pins() (button identified long ago), the P7 triple-probe,
the CRATE multi-fallback + read-back spam (now: one write + one read-back),
the unused alert_lvl, and the hardcoded device MAC in ble_notice_handler.
Follow-up pass #2: the build stamp is now FW_BUILD_TS (__DATE__/__TIME__
baked in main.cpp itself) - lt_get_build_timestamp() lives in the LibreTiny
core object, which incremental builds reuse (LT freezes it there on purpose
for compiler caching), so it can stay identical across rebuilds and make the
OTA fingerprint mistake a freshly applied image for the old one; /history
now binary-searches the 24 h window start in EVERY ping-pong sector, not
just the oldest (the newer sector alone can span more than a day).
Not applied: "failed OTA may leave an applicable image" - the Tuya
bootloader only applies once lt_ota_end() has written the activation
header; a failed upload never activates. Kept as-is.

### LED LANGUAGE v2 - build67 (2026-12-13; supersedes build66)
- Hold flow: steady 1 Hz pulses while counting the 5 s ("tick...tick...");
  FAST flashing (~5 Hz) once complete while the finger is down = "release
  me"; on release 3 quick blinks, then the OTA AP + 1 Hz heartbeat. Stuck
  button auto-proceeds after 20 s.
- Released too early (< 5 s): LED FADES OUT (~0.4 s software PWM fade; GPIO16
  has no HW PWM) = unique "not OTA - normal cycle" signature.
- OTA upload feedback (site offers none until the final response):
  ~20 Hz busy flicker while receiving chunks; then COUNTABLE message blinks
  (build68: 150 ms on / 220 ms off ~= 3 Hz - the old 20/25 ms tempo looked
  like a glitch to the eye): 5 blinks = accepted (staged; rebooting);
  3 blinks = rejected. Quick tempo (led_blink) stays for tiny status blips.
- Deferred apply confirmation: the accept path writes 'COTA' @0x1DD000
  (scratch sector, erased+rewritten per OTA); the next boot blinks 5x ONLY
  if the freshly applied image is running, then clears it. Old firmware has
  no check, so no blinks after reboot = bootloader rejected the image.
  Handshake starts working from the OTA AFTER the first build67 flash.

### WEB PANEL v3 - build65 (2026-12-13): adv window + rate + history + live
- New settings (struct v3): advertising window ms (200..5000, default
  CFG_ADV_MS) and CHT8310 conversion rate code 0..7 (default
  CFG_ALERT_RATE_CODE; programmed at alert-arm + pre-sleep hygiene). Both
  runtime, stored like the rest.
- /diag now includes a LIVE sensor read (temp/hum, x100 ints, reported incl.
  offset; -30000 = read failed) + rate + adv; the page's diag line shows
  "T xx.x C / xx % | rate rN | ..." refreshed every 1.5 s.
- 24 h history: 8-byte samples {t_s, t_x100(+offset), rh_x100} appended once
  per wake into a 4 KB sector at userdata 0x1DC000 (right after settings).
  Sequential writes into erased flash (no per-write erase); sector resets
  when full (511 samples - several days at typical rates). t_s estimated
  across reboots: timer wakes add sleep_s exactly, alert wakes +20 s
  (no readable RTC counter in LibreTiny). /history streams the last 24 h as
  {"n":N,"d":[[dt,t100,rh100],...]}; the page draws a 2-line canvas chart
  (red temp, blue humidity, auto-scaled) + min/max/span summary.
- Caveats: graph gets its own x-scale from sample timestamps (mixed
  timer/alert spacing is honest but non-uniform); history starts after this
  OTA (no backfill); settings v1/v2 blobs are ignored -> defaults.

### WEB SETTINGS PANEL v2 - build64 (2026-12-13)
- Bug found after build63: "Reboot now" dead, save required a battery
  pull. Root cause: the phone's captive-portal webview silently returns
  false from confirm() (and the reboot used an async fetch behind it). Fix:
  rb() is now a plain location='/reboot' navigation (no confirm, no fetch).
  Saved settings still apply "from next wake" unless Reboot now is pressed.
- Settings struct v2 (+ toff/led/name); v1 blobs are ignored -> defaults.
- New panel controls: temp offset (-5..+5 C, applied to the REPORTED value
  only; the alert window keeps using raw readings = relative changes equal),
  BLE name (10 chars max - adv packet limit! sanitized A-Z a-z 0-9 - _),
  LED blinks on/off (led_set() gated), Reset settings (/reset -> erase
  userdata + reload compile defaults + auto-return via meta refresh).
- /config JSON now {tx,sleep,hyst,toff,led,name,fw,stored}; /diag adds
  {fw,mac}; the page shows the running build timestamp (so you can confirm
  which OTA actually landed!).
- Planned/suggested next (not yet implemented): alert reactivity preset
  (rate code + FQ), adv window ms, adv interval, battery % endpoints.

### WEB SETTINGS PANEL - build63 (2026-12-13)
- The OTA/web page now has a Settings section: BLE TX power (slider 0..79,
  0 = factory cal), poll interval (60..86400 s), alert hysteresis
  (0.2..5.0 C), Save + "Reboot now" buttons. Captive portal + /config
  (GET reads JSON, GET ?tx=&sleep=&hyst= saves) + /reboot + /diag all live
  on 192.168.4.1; the panel auto-loads current values on page open.
- Persistence: stored in the unused Tuya "userdata" partition @0x1DB000
  (4K-aligned, single slot, magic 'CBUS' + CRC32; corrupt/absent -> CFG_*
  compile defaults). Survives OTA flashes and deep-sleep reboots; the OTA
  staging (0x12A000..0x1D0000) never touches it.
- Applied at boot in setup() via cbu_settings_apply(); consumers now use
  g_cfg_tx_idx (ble_stack_up), g_cfg_sleep_s (deep-sleep timer + logs),
  g_cfg_hyst_c (CHT8310 alert window + logs). Compile-time CFG_* remain
  fallback defaults; /diag reports the configured (not live) tx idx.
- Hysteresis changes arm from the next normal wake (window is programmed
  around each fresh reading); "Reboot now" applies everything instantly.

### BLE TX 79 POWER COST - the honest math (2026-12-13)
- MEASUREMENT CORRECTION (finer re-test): idx 1 ~= 70 mA, idx 79 ~= 80 mA.
  The PA contributes only ~10 mA across the WHOLE 0..79 range - the ~70 mA
  floor is the MCU+modem awake current (matches NOTES: "awake current is
  the modem+MCU floor, not TX bursts"). Revised cost of max TX: +10 mA x
  2 s x ~73 wakes/day ~= 0.41 mAh/day on ~2.7 = ~+15 % => ~12 -> ~10
  months on AAA (not the earlier pessimistic 9); L91 unaffected (~26+ mo).
  Bottom line: KEEP idx 79 - the range costs ~5.6 uA of average current.
- Earlier (relied on by v1 panel notes): active 60 mA -> 80 mA = +27 %.
- Model (NOTES numbers: 2 s/wake, 1 h period, 18.7 uA sleep measured):
  - per wake: 2 s x 80 mA = 0.0444 mAh (was 0.0333 at 60 mA)
  - hourly wakes: 24 x 0.0444 = 1.07 mAh/day (was 0.80)
  - alert wakes (reactive preset, ~49/day winter): 2.18 mAh/day (was 1.5)
  - sleep: 0.45 mAh/day (unchanged)
  - total ~3.7 mAh/day vs 2.7 before = +27-ish % energy; average drawn
    current penalty is only ~11 uA (20 mA x 2 s / 3600 s).
- Life on 2xAAA (~1000 mAh usable): ~9 months nominal (was ~12), ~7 winter
  (was ~9-10). On L91 lithium AAA (~2900 mAh, cold-proof, high pulse):
  ~26 months at max power. => recommendation: KEEP idx 79 + move to L91
  for the van; or if staying alkaline, CFG_ALERT_DELTA_C 1.0f halves the
  alert-wake term and roughly cancels the TX boost cost (back to ~12 mo).
- TX power stays a one-line OTA knob: CFG_BLE_TX_IDX 0=factory 19 / 60=mid
  / 79=max.

### BATTERY ADC + BLE TX POWER - build61 (2026-12-13, post-UART-desolder)
- Battery under-read (~1.9 V reported vs 3.17 V measured on fresh AAA):
  root cause = wrong scale constant from a bad "x1.2 divider" community note.
  TRUTH: LT analogRead() on BK7231N maps 0..2400 mV at the pin to 0..1023
  (wiring_analog.c: raw*2400/2048 then 1024*v/2400); the board divider is
  2:1 (3.17 V -> raw ~675 fits exactly). New K = 2400/1024*2 = 4.6875
  mV/LSB. The old saturated raw=1023 bench readings were a FLOATING input
  (battery holder empty) - not a divider problem. Percent scale: 2200 mV =
  0 %, 3200 mV = 100 % (fresh 2xAAA). UX effect: BTHome volt now ~3.17 V,
  pct ~97 %.
- BLE TX power low: root cause = conservative factory cal power index.
  ble_main.c does tx_pwr_idx = manual_cal_get_ble_pwr_idx(19) (~idx 19 of
  0..79 - matches the 0x13 in TXPWR_TAB_BLE @ch19 seen in the stock dump).
  ble_rf_port.c re-applies ble_cal_set_txpwr(tx_pwr_idx) on EVERY
  WiFi<->BLE RF handover, so overriding the global once (right after
  ble_entry/READY in ble_stack_up) boosts all subsequent adverts.
  New knob CFG_BLE_TX_IDX (0 = factory, else force; build61 = 60).
- Cal protection context (post-ESPHome-experiment): tuya layout has
  download 0x12A000+0xA6000 ENDING at 0x1D0000 where calibration starts;
  a tuya-flavor foreign uf2 stays partition-bounded, so the cal survived
  (still verify: /diag "calok").
- UART-free diagnostics: /diag JSON endpoint (bat raw/mV/pct, heap, uptime,
  txidx, cal smoke-read of 0x1D0000 "TLV\0" magic) + live panel on the OTA
  page (polled every 1.5 s). This is now the calibration/verification loop
  that used to be serial logs.
- Flash path is OTA-only now (UART desoldered): hold P14 5 s -> open AP
  auto-pops the page; PC upload via ota_pull.ps1 (now points at
  ota_build61.uf2).

### CROSS-FIRMWARE EXPERIMENT - ESPHome uf2 accepted (2026-12-13)
- Curiosity test: a foreign ESPHome uf2 (2,575,360 B) through the OTA page.
  lt_ota accepted it fully: "OTA OK (2575360 bytes) -> reboot". So the file
  was built for the BK7231N family (family-id validation passed) and its
  UF2 carried a full download-partition set.
- After the reboot: total UART silence (no Tuya bootloader banner, no
  cbu-th lines, no reset loop) = the stock bootloader did NOT fall back to
  our app - it took/applied the staged image. No "esphome-web-*" fallback
  AP appeared, so ESPHome was either running with serial logging disabled
  (and possibly joined my WiFi) or parked silently. Chip was alive
  throughout (ltchiptool ROM handshake was instant).
- Recovery: ltchiptool flash write of build60 via UART, 72.5 s, verified,
  chip back to production firmware. Lesson: the OTA page is a
  flash-anything-under-BK7231N gate - the family-id check is the only
  guard; a tuya-layout ESPHome image would even convert the device
  legitimately. Acceptable because the AP only exists during a 5 s
  deliberate button hold; brick-proof path = UART DTR/RTS reset into the
  ROM bootloader always worked.

### OTA UX v2 - build60 (2026-12-13, OPEN AP + captive portal + 5 s hold)
- CFG_OTA_HOLD_MS 1500 -> 5000. While counting the hold down the LED pulses
  every 500 ms (visual "keep holding" feedback). Short press is still NOT
  OTA - it just wakes + reports (the button is also a deep-sleep wake src).
- AP is now OPEN: CFG_OTA_AP_PASS "" -> softAP(ssid, NULL). Rationale: the
  AP only exists while someone physically holds the button for 5 s.
- Captive portal: WiFiUDP DNS responder (port 53) answers EVERY A query with
  192.168.4.1; ota_http_client() serves the page on "/" and 302-redirects
  everything else -> phones/laptops auto-pop the sign-in sheet. Verified
  compile + boot60 flashed via UART (ltchiptool, 72 s) + adv heard on air.
- Upload validation: lt_ota ctx.bytes_written==0 (no valid UF2 blocks, e.g. a
  wrong tiny file) now returns "FAILED: no firmware data" instead of a lying
  OK + pointless reboot. Fixes the 187-byte incident.
- Windows WiFi profile ota_ap_profile.xml switched to open/none and re-added
  (netsh wlan add profile user=current). ota_pull.ps1 unchanged.
- build60 uf2 copy for phones: ota_build60_open.uf2 (2,411,008 B).

### OTA RESOLVED + VERIFIED END-TO-END (2026-12-13)
- Stock Tuya bootloader DOES apply the LT OTA staging image from 0x12A000.
  Proven: curl-uploaded ota_prod_build58.uf2 via the device AP; device
  answered "OK: firmware written, rebooting now..."; next boot ran the NEW
  firmware with `OTA check (force=0 ...)` + full production cycle.
- P14 button trigger VERIFIED on hardware: held 1.5 s at boot ->
  "button held 1500 ms -> OTA mode" -> AP up. (P14 idles high; P8 idles low
  - that's the relay-gate pin, not a button.)
- Web UI verified from a browser (GET / + favicon served). POST /ota works;
  NOTE: handler currently answers "OK" even for tiny non-UF2 bodies (e.g.
  a 187-byte wrong-file pick) - harmless (nothing is written) but the
  response message should validate bytes_written>0 before claiming OK.
- Tooling: ota_pull.ps1 (PC; joins CBU-TH-OTA, uploads
  ota_prod_build58.uf2, restores home WiFi) OR any phone browser:
  join CBU-TH-OTA (open network) -> http://192.168.4.1/ -> pick the .uf2.
- Tooling lesson: joining the device AP from the dev PC kills its own
  internet for the duration (the AP has no uplink) - keep the upload step
  scripted/detached so nothing important is mid-flight when WiFi switches.

## Risks
- BDK BLE advertising from a bare app is unexplored territory (first public
  project to do so on BK7231N) - the ESPHome component only scans.
- BLE stack bring-up time per wake is unknown; may raise avg current.
- Keep the stock firmware dump: if the BLE path proves hopeless mid-way, we
  can restore or fall back to an OpenBeken/ESPHome WiFi build (6 months @
  hourly deep sleep per Elektroda).

## References
- BTHome format: https://bthome.io/format/
- ESPHome bk72xx_ble bring-up: esphome/components/bk72xx_ble/bk72xx_ble.cpp
- OpenBeken CHT8305/8310 driver: OpenBK7231T_App src/driver/drv_cht8305.c
- HA forum thread (pins, cfg): community.home-assistant.io topic 1038558
- Elektroda: "Tuya Wifi Temp/Humidity Sensor BK7231N / S8310 (CTH8310) /
  2xAAA Battery / No Display / PCB_576P1-v1" (battery-drain + OpenBeken notes)
