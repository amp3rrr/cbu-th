// -----------------------------------------------------------------------------
// cbu-th - BLE-only BTHome firmware for the Tuya CBU (BK7231N) + CHT8310
//          battery temperature/humidity sensor
//
// Hardware (confirmed via community teardowns of the CBU + CHT8310 board
// family, Tuya TH01/TH08 style, PCB_576P1-V1.x, 2xAAA):
//   - CBU module = Beken BK7231N, BLE 5.1, 2 MiB flash
//   - Sensylink CHT8310 temp/humidity sensor, I2C 0x40
//     SDA = P22 (GPIO22), SCL = P20 (GPIO20)  [bit-banged I2C]
//   - Status LED on GPIO16 (active-low, verified)
//   - Battery ADC on P23, 2:1 divider, 2.2 V = 0 %, 3.2 V = 100 %
//
// Behaviour: each wake is a full reboot from deep sleep --
//   boot -> brief WiFi prime (latches the shared RF gate; radio off again)
//   -> read sensor (+ battery) -> broadcast BTHome v2 over BLE -> deep
//   sleep -> repeat.
//
// References:
//   BTHome v2:        https://bthome.io/format/  (UUID 0xFCD2, devinfo 0x40)
//   Beken BDK BLE:    framework-beken-bdk 3.0.78, driver/ble/ble_5_1
//   Bring-up pattern: ESPHome components/bk72xx_ble/bk72xx_ble.cpp
//   Deep sleep API:   lt_deep_sleep_config_timer() / lt_deep_sleep_enter()
// -----------------------------------------------------------------------------

#include <Arduino.h>
#include <libretiny.h>
#ifndef CFG_WIFI_BRINGUP
#define CFG_WIFI_BRINGUP 1  // WiFi subsystem init is REQUIRED for BLE RF (A/B proven)
#endif
#ifndef CFG_OTA_EN
#define CFG_OTA_EN 0
#endif
#if CFG_RXTEST || CFG_WIFI_BRINGUP || CFG_OTA_EN
#include <WiFi.h>
#endif

// Compile-time build stamp, baked by THIS translation unit. Do NOT use
// lt_get_build_timestamp(): it lives in the LibreTiny core object, which
// incremental builds reuse while only main.cpp changes - the stamp would
// stay frozen across rebuilds, breaking the OTA fingerprint (a freshly
// applied image would look like "same build") and the fw field shown by
// /diag and /config.
static const char FW_BUILD_TS[] = __DATE__ " " __TIME__;

// ------------------------------- configuration ------------------------------
#ifndef CFG_PIN_SDA
#define CFG_PIN_SDA 22
#endif
#ifndef CFG_PIN_SCL
#define CFG_PIN_SCL 20
#endif
#ifndef CFG_PIN_LED
#define CFG_PIN_LED 16
#endif
#ifndef CFG_LED_ACTIVE_LOW
#define CFG_LED_ACTIVE_LOW 1
#endif
#ifndef CFG_PIN_BAT
#define CFG_PIN_BAT 23
#endif
#ifndef CFG_BAT_MV_PER_LSB
// analogRead() on BK7231N = linear 10-bit map of 0..2400 mV at the pin
// (libretiny wiring_analog.c: raw*2400/2048, then 1024*voltage/2400).
// The board divider is 2:1 (measured 2026-12-13: fresh 3.17 V batteries ->
// raw ~675). => 2400/1024*2 = 4.6875 mV per LSB. (The old 2.815 value came
// from an incorrect "x1.2 divider" community note and under-read by ~40%.)
#define CFG_BAT_MV_PER_LSB 4.6875f
#endif
#ifndef CFG_BAT_PCT_MV0
#define CFG_BAT_PCT_MV0 2200  // 0 %  (2 x AAA alkaline, per community config)
#endif
#ifndef CFG_BAT_PCT_MV100
#define CFG_BAT_PCT_MV100 3200  // 100 % (fresh 2 x AAA ~3.2 V, measured 3.17 V)
#endif
#ifndef CFG_BLE_TX_IDX
// BLE TX power index override (0 = keep SDK/factory calibration value).
// This device's factory cal yields idx ~19 (conservative Tuya battery
// tuning); the SDK range is 0..79 (uart_ble.c DUT tool clamps at 79 = max).
// 79 = MAX POWER (A/B tested 2026-12-13: big range win for ~10 mA).
// Verify with RSSI A/B / real-world range; battery impact is negligible
// (TX duty ~1.5 % of each wake window). Fall back to 60 if range vs drain
// ever argues otherwise.
#define CFG_BLE_TX_IDX 79
#endif
#ifndef CFG_SLEEP_SECONDS
#define CFG_SLEEP_SECONDS 60
#endif
#ifndef CFG_ADV_MS
#define CFG_ADV_MS 1200  // how long to keep advertising per wake (ms)
#endif
#ifndef CFG_RXTEST
#define CFG_RXTEST 0  // 1 = on-device TX/RX self-test (see setup() / rxtest_phase)
#endif
#ifndef CFG_ADV_INTERVAL
// BLE advertising interval in 0.625 ms units. 0x20 = 20 ms (the protocol
// minimum, ~50 packets/s - VERY wasteful), 0x80 = 80 ms (~12-15 packets per
// 1.2 s window - plenty for BTHome receivers, ~4x less radio energy).
#define CFG_ADV_INTERVAL 0x80
#endif
#ifndef CFG_SENSOR_PROBE
#define CFG_SENSOR_PROBE 0  // 1 = probe I2C pins/power gate at boot (sensor_probe)
#endif
#ifndef CFG_ADV_NAME
#define CFG_ADV_NAME "CBU-TH"
#endif
// --------------- CHT8310 ALERT ("wake on 1C change") -----------------------
// The sensor's open-drain ALERT pin (P7 on this board, external 10k pull-up)
// wakes the MCU from deep sleep when the temperature deviates from the last
// reported value by CFG_ALERT_DELTA_C. The RTC timer (CFG_SLEEP_SECONDS) stays
// armed as the safety refresh: whichever fires first wins. Proven pattern on
// this exact hardware: OpenBeken's CHT_Alert + PinDeepSleep (elektroda 2024).
#ifndef CFG_ALERT_EN
#define CFG_ALERT_EN 0
#endif
#ifndef CFG_ALERT_PIN
#define CFG_ALERT_PIN 7  // ALERT line GPIO (-1 disables)
#endif
#ifndef CFG_ALERT_DELTA_C
#define CFG_ALERT_DELTA_C 1.0f  // re-wake when |T - last reported| >= this
#endif
// Conversion rate code (reg 0x04 CR[2:0]): 0=120s 1=60s 2=10s 3=5s
// 4=1s(def) 5=500ms 6=250ms 7=125ms. 10 s + FQ_2 => reacts in <=~20 s.
#ifndef CFG_ALERT_RATE_CODE
#define CFG_ALERT_RATE_CODE 2
#endif
// Alert fault queue (consecutive violations): 0=FQ1 1=FQ2 2=FQ4 3=FQ6.
#ifndef CFG_ALERT_FQ_MODE
#define CFG_ALERT_FQ_MODE 1
#endif
// 1 = wake when ALERT line goes LOW (active-low, this board), 0 = high.
#ifndef CFG_ALERT_WAKE_LOW
#define CFG_ALERT_WAKE_LOW 1
#endif
// Arm the P7 GPIO wake at all (0 = RTC timer only; used by diagnostics).
#ifndef CFG_ALERT_WAKE_GPIO
#define CFG_ALERT_WAKE_GPIO 0
#endif
// ------------- persistent user settings (editable from the web panel) ------
// Runtime-tunable knobs (BLE TX power / poll interval / alert hysteresis),
// saved from the OTA page and stored in the (otherwise unused) Tuya
// "userdata" partition -> survives OTA flashes and deep-sleep reboots.
// CRC-guarded: absent or corrupt data = the CFG_* compile defaults apply.
#define CFG_SETTINGS_ADDR 0x1DB000u  // userdata start (tuya layout), 4K-aligned
typedef struct {
  uint32_t magic;      // 'CBUS' = 0x53554243
  uint16_t version;    // 4
  uint8_t tx_idx;      // BLE TX power idx: 0 = factory cal, else 0..79
  uint8_t led_en;      // LED blinks enabled (0/1)
  uint32_t sleep_s;    // poll interval seconds (60..86400) - u32, fits 24 h!
  uint16_t hyst_x100;  // alert hysteresis in 0.01 C (20..500 = 0.2..5.0 C)
  int16_t toff_x100;   // reported temperature offset, 0.01 C (-500..500)
  uint16_t adv_ms;     // advertising window per wake (200..5000 ms)
  uint8_t rate_code;   // CHT8310 conversion rate 0..7 (0=120s .. 7=125ms)
  char name[11];       // BTHome adv name (<= 10 chars; BLE adv packet limit)
  uint32_t crc;        // CRC32 over the preceding bytes
} cbu_settings_t;

static uint8_t g_cfg_tx_idx = CFG_BLE_TX_IDX;       // effective current values
static uint32_t g_cfg_sleep_s = CFG_SLEEP_SECONDS;
static float g_cfg_hyst_c = CFG_ALERT_DELTA_C;
static float g_cfg_toff = 0.0f;  // reported temp offset (C); raw used for alert
static bool g_cfg_led = true;
static char g_cfg_name[11] = CFG_ADV_NAME;  // must fit CFG_ADV_NAME!
static uint16_t g_cfg_adv_ms = CFG_ADV_MS;
static uint8_t g_cfg_rate = CFG_ALERT_RATE_CODE;
static bool g_cfg_stored = false;

static uint32_t cbu_crc32(const uint8_t *d, size_t n) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (int k = 0; k < 8; k++)
      crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
  }
  return ~crc;
}

static bool cbu_settings_save(void) {
  cbu_settings_t s;
  memset(&s, 0, sizeof(s));
  s.magic = 0x53554243u;
  s.version = 4;
  s.tx_idx = g_cfg_tx_idx;
  s.led_en = g_cfg_led ? 1 : 0;
  s.sleep_s = g_cfg_sleep_s;
  s.hyst_x100 = (uint16_t)(g_cfg_hyst_c * 100.0f + 0.5f);
  s.toff_x100 = (int16_t)(g_cfg_toff * 100.0f + (g_cfg_toff < 0 ? -0.5f : 0.5f));
  s.adv_ms = g_cfg_adv_ms;
  s.rate_code = g_cfg_rate;
  memset(s.name, 0, sizeof(s.name));
  strncpy(s.name, g_cfg_name, sizeof(s.name) - 1);
  s.crc = cbu_crc32((const uint8_t *)&s, sizeof(s) - 4);
  if (!lt_flash_erase_block(CFG_SETTINGS_ADDR)) return false;
  if (lt_flash_write(CFG_SETTINGS_ADDR, (const uint8_t *)&s, sizeof(s)) !=
      sizeof(s))
    return false;
  g_cfg_stored = true;
  return true;
}

static void cbu_settings_apply(void) {
  cbu_settings_t s;
  bool ok = (lt_flash_read(CFG_SETTINGS_ADDR, (uint8_t *)&s, sizeof(s)) ==
             sizeof(s)) &&
            s.magic == 0x53554243u && s.version == 4u &&
            cbu_crc32((const uint8_t *)&s, sizeof(s) - 4) == s.crc;
  if (ok) {
    if (s.tx_idx <= 79) g_cfg_tx_idx = s.tx_idx;
    if (s.sleep_s >= 60 && s.sleep_s <= 86400) g_cfg_sleep_s = s.sleep_s;
    if (s.hyst_x100 >= 20 && s.hyst_x100 <= 500)
      g_cfg_hyst_c = s.hyst_x100 / 100.0f;
    if (s.toff_x100 >= -500 && s.toff_x100 <= 500)
      g_cfg_toff = s.toff_x100 / 100.0f;
    if (s.adv_ms >= 200 && s.adv_ms <= 5000) g_cfg_adv_ms = s.adv_ms;
    if (s.rate_code <= 7) g_cfg_rate = s.rate_code;
    g_cfg_led = s.led_en != 0;
    if (s.name[0] != 0) {
      memset(g_cfg_name, 0, sizeof(g_cfg_name));
      strncpy(g_cfg_name, s.name, sizeof(g_cfg_name) - 1);
    }
    g_cfg_stored = true;
  }
  Serial.printf("[cbu-th] settings %s: tx=%u sleep=%u hyst=%.2f\r\n",
                ok ? "stored" : "defaults", (unsigned)g_cfg_tx_idx,
                (unsigned)g_cfg_sleep_s, (double)g_cfg_hyst_c);
}
// ---------------- wake-speed tunables (2026-12-13 "faster wake") -----------
// Goal: same 1.2 s advertising window, less total awake time per cycle.
#ifndef CFG_LED_ON_MS
#define CFG_LED_ON_MS 20  // was 40 (blinks: boot 2-3x, adv verdict 3x)
#endif
#ifndef CFG_LED_OFF_MS
#define CFG_LED_OFF_MS 25  // was 60
#endif
// "Message" blink tempo for OTA patterns where the COUNT matters and must be
// countable by eye (5 = accepted/confirmed, 3 = rejected). The 20/25 ms
// led_blink() tempo reads as a glitch, not a message (bench-tested
// 2026-12-13: too fast to count by eye).
#ifndef CFG_LED_MSG_ON_MS
#define CFG_LED_MSG_ON_MS 150
#endif
#ifndef CFG_LED_MSG_OFF_MS
#define CFG_LED_MSG_OFF_MS 220
#endif
#ifndef CFG_WIFI_PRIME_MS
#define CFG_WIFI_PRIME_MS 150  // was 300: RF-gate prime on-time (VERIFY ON AIR)
#endif
#ifndef CFG_WIFI_PRIME_OFF_MS
#define CFG_WIFI_PRIME_OFF_MS 60  // was 200: radio-off settle after prime
#endif
// ------------------- OTA ("update over WiFi AP") ---------------------------
// Hold the pair button (P14) >= CFG_OTA_HOLD_MS (5 s) -> the device wakes
// and enters OTA mode: open WiFi AP + captive portal + web page that accepts
// the PlatformIO firmware.uf2; the UF2's device:download RBL goes to the
// bootloader's OTA staging area (0x12A000, Tuya layout) which the stock
// bootloader applies on reboot - the same mechanism the Tuya cloud OTA
// uses. UART-free updates.
//
// The AP is deliberately OPEN: it only exists while
// someone physically holds the button for 5 s, so a passer-by in range
// during a maintenance window started by hand is an acceptable
// trade-off (and the flasher is provoked deliberately).
// Phones auto-pop the OTA page: a DNS responder answers EVERY A query with
// 192.168.4.1, and HTTP redirects (302) on the OS connectivity-probe URLs
// trigger the "Sign in to network" captive-portal sheet.
#ifndef CFG_OTA_EN
#define CFG_OTA_EN 0
#endif
#ifndef CFG_OTA_BTN_PIN
#define CFG_OTA_BTN_PIN 14  // pair button (-1 = no button trigger)
#endif
#ifndef CFG_OTA_HOLD_MS
#define CFG_OTA_HOLD_MS 5000  // hold time to enter OTA mode (was 1500)
#endif
#ifndef CFG_OTA_WINDOW_S
#define CFG_OTA_WINDOW_S 600  // OTA mode auto-exit (reboot) after N seconds
#endif
#ifndef CFG_OTA_AP_SSID
#define CFG_OTA_AP_SSID "CBU-TH-OTA"
#endif
#ifndef CFG_OTA_AP_PASS
#define CFG_OTA_AP_PASS ""  // empty string = OPEN network (see note above)
#endif
#ifndef CFG_OTA_FORCE
#define CFG_OTA_FORCE 0  // 1 = boot straight into OTA mode (bench builds)
#endif
#ifndef CFG_OTA_BTN_WAKE
#define CFG_OTA_BTN_WAKE 1  // arm the button as a deep-sleep wake source
#endif
// Optional fallback: if the AP fails, join this hotspot instead (STA mode is
// the rock-solid path on this chip). Set to the phone/PC hotspot used for
// maintenance. Empty SSID = fallback disabled.
#ifndef CFG_OTA_STA_SSID
#define CFG_OTA_STA_SSID "cbu-hotspot"
#endif
#ifndef CFG_OTA_STA_PASS
#define CFG_OTA_STA_PASS "changeme12"  // placeholder - set your own hotspot key
#endif
// Static IP in OTA mode => the page is ALWAYS at http://<these 4 octets>/
// regardless of the network's DHCP. Works with any router or phone hotspot
// (no AP naming needed - iOS friendly).
#ifndef CFG_OTA_STA_IP_A
#define CFG_OTA_STA_IP_A 192
#define CFG_OTA_STA_IP_B 168
#define CFG_OTA_STA_IP_C 8
#define CFG_OTA_STA_IP_D 50
#endif
// Host a self-contained AP (the production OTA path; enabled in
// platformio.ini) or fall back to joining a known hotspot? The STA fallback
// exists for environments where AP mode misbehaves. (The early "AP-start
// crashes" were a bench power brownout, not the SDK - see NOTES.md.)
#ifndef CFG_OTA_AP_TRY
#define CFG_OTA_AP_TRY 1
#endif
#ifndef CFG_I2C_DELAY_US
#define CFG_I2C_DELAY_US 10  // ~50 kHz soft I2C (margin for weak pull-ups)
#endif

// CHT8310 register map (Sensylink; same family as CHT8305/CHT8315).
// CHT8310 Advanced Datasheet Ver1.1 (2023-09-27), Table 1 + sect. 1.1.3-1.2.
#define CHT_ADDR7 0x40
#define CHT_REG_TEMP 0x00     // RO, 2 bytes, 13-bit (>>3), 0.03125 degC/LSB, signed
#define CHT_REG_HUM 0x01      // RO, 2 bytes, 15-bit (&0x7FFF) / 32768 * 100 %
#define CHT_REG_STATUS 0x02   // RO, alert flags: bit6 THA bit5 TLA bit4 HHA bit3 HLA
                              // (a READ of this register releases the latched ALERT)
#define CHT_REG_CFG 0x03      // RW 2 bytes. MSB: 0x08 normal / |0x40=SD shutdown.
                              // LSB: 0x80 | POL<<5 | SRC<<3 | FQ<<1 | 1  (alert cfg)
#define CHT_REG_CRATE 0x04    // RW 2 bytes, CR[2:0] @ LSB: 0=120s..7=125ms (def 100=1s)
#define CHT_REG_T_HL 0x05     // RW 2 bytes, temp high limit ((deg/0.03125)<<3, s16 BE)
#define CHT_REG_T_LL 0x06     // RW 2 bytes, temp low limit
#define CHT_REG_H_HL 0x07     // RW 2 bytes, humidity high limit (H%*327.68)
#define CHT_REG_H_LL 0x08     // RW 2 bytes, humidity low limit
#define CHT_REG_ONESHOT 0x0F  // write {0x00, 0x00}: trigger one measurement
#define CHT_REG_SWRST 0xFC    // software reset
#define CHT_REG_ID 0xFE       // 0x5959 = CHT8310 (some batches 0x8215 @ 0xFE)

// BTHome v2
#define BTHOME_UUID_LE_LO 0xD2  // UUID 0xFCD2, little-endian on air
#define BTHOME_UUID_LE_HI 0xFC
#define BTHOME_DEVINFO 0x40  // v2, unencrypted, not trigger-based, generic type

// GAPM advertising property bits: ADV_PROP_CONNECTABLE_POS (=0) and
// ADV_PROP_SCANNABLE_POS are enum members of adv_prop_bf_t in ble_api_5_x.h
// (do NOT redefine them as macros - that corrupts the enum). Beken's own adv
// helper (ble_ui.c: bk_ble_create_advertising) sets both bits. With prop = 0
// the controller rejects the GAPM_SET_SCAN_RSP_DATA step with
// GAP_ERR_COMMAND_DISALLOWED (0x43) and advertising never starts.

// ---------------------------------- helpers ---------------------------------
// Raw pin write. led_set() honors the web-panel LED setting (silences the
// normal wake blinks); led_set_force() bypasses it so the button-hold and
// OTA feedback stay visible even with wake blinks disabled - those moments
// are deliberate user interactions, not background noise.
static void led_write(bool on) {
#if CFG_PIN_LED >= 0
#if CFG_LED_ACTIVE_LOW
  digitalWrite(CFG_PIN_LED, on ? LOW : HIGH);
#else
  digitalWrite(CFG_PIN_LED, on ? HIGH : LOW);
#endif
#else
  (void)on;
#endif
}

static void led_set(bool on) {
  if (!g_cfg_led) on = false;  // LED can be disabled from the web panel
  led_write(on);
}

static void led_set_force(bool on) { led_write(on); }

static void led_blink(int times) {
#if CFG_PIN_LED >= 0
  for (int i = 0; i < times; i++) {
    led_set(true);
    delay(CFG_LED_ON_MS);
    led_set(false);
    delay(CFG_LED_OFF_MS);
  }
#else
  (void)times;
#endif
}

// Software fade-out (GPIO16 has no hardware PWM channel on this chip):
// 20 frames of 20 ms with the on-time shrinking 20->1 ms = a ~0.4 s fade to
// dark. Used as the unique "you released too early - normal cycle, no OTA"
// signature.
static void led_fade_out(void) {
  for (int step = 20; step >= 1; step--) {
    led_set_force(true);
    delay(step);
    led_set_force(false);
    delay(20 - step);
  }
}

// Deliberately SLOW, countable blinks for OTA messages (see config comments).
static void led_msg_blinks(int times) {
#if CFG_PIN_LED >= 0
  for (int i = 0; i < times; i++) {
    led_set_force(true);
    delay(CFG_LED_MSG_ON_MS);
    led_set_force(false);
    delay(CFG_LED_MSG_OFF_MS);
  }
#else
  (void)times;
#endif
}

// Error signature: three fast flashes ("anything is wrong"). Success is a
// single short blink (inlined where the verdict is known). Chosen
// 2026-12-13: no boot blink, LED silent until transmission is confirmed.
static void led_error(void) {
#if CFG_PIN_LED >= 0
  for (int i = 0; i < 3; i++) {
    led_set(true);
    delay(15);
    led_set(false);
    delay(20);
  }
#endif
}

// ------------------------------ soft I2C (default P22/P20) ------------------
// Pins are runtime variables so the boot-time sensor probe can try candidates.
static uint8_t g_i2c_sda = CFG_PIN_SDA;
static uint8_t g_i2c_scl = CFG_PIN_SCL;
static int8_t g_sensor_gate = -1;  // optional sensor power-gate pin (-1 = none)
static uint8_t g_gate_drive = 0;   // 0=strong HIGH, 1=strong LOW, 2=pull-up, 3=pull-down

static void gate_apply(uint8_t pin, uint8_t mode) {
  switch (mode) {
    case 0: pinMode(pin, OUTPUT); digitalWrite(pin, HIGH); break;
    case 1: pinMode(pin, OUTPUT); digitalWrite(pin, LOW); break;
    case 2: pinMode(pin, INPUT_PULLUP); break;
#ifdef INPUT_PULLDOWN
    case 3: pinMode(pin, INPUT_PULLDOWN); break;
#else
    case 3: pinMode(pin, INPUT); break;
#endif
  }
}

static void gate_release(uint8_t pin) { pinMode(pin, INPUT); }

static uint16_t g_i2c_delay_us = CFG_I2C_DELAY_US;  // raised while probing
static inline void i2c_dly() { delayMicroseconds(g_i2c_delay_us); }
// Software open-drain, done as a pin-mode toggle: release = INPUT_PULLUP
// (High-Z + weak pull, the real bus pulls up), drive = OUTPUT + LOW.
// LibreTiny's OUTPUT_OPENDRAIN did not release the line in practice (probe
// evidence: unrelated/unconnected pins read back HIGH and even fake-ACKed,
// while the real bus never ACKed anything) - this toggle form works anywhere.
static inline void sda_hi() { pinMode(g_i2c_sda, INPUT_PULLUP); }
static inline void sda_lo() { pinMode(g_i2c_sda, OUTPUT); digitalWrite(g_i2c_sda, LOW); }
static inline void scl_hi() { pinMode(g_i2c_scl, INPUT_PULLUP); }
static inline void scl_lo() { pinMode(g_i2c_scl, OUTPUT); digitalWrite(g_i2c_scl, LOW); }

static void i2c_init_pins(uint8_t sda, uint8_t scl) {
  g_i2c_sda = sda;
  g_i2c_scl = scl;
  sda_hi();
  scl_hi();
}

static void i2c_init() { i2c_init_pins(g_i2c_sda, g_i2c_scl); }

static bool i2c_start() {
  sda_hi(); scl_hi(); i2c_dly();
  sda_lo(); i2c_dly();  // SDA falls while SCL high
  scl_lo(); i2c_dly();
  return true;
}

static void i2c_stop() {
  sda_lo(); i2c_dly();
  scl_hi(); i2c_dly();  // SDA rises while SCL high
  sda_hi(); i2c_dly();
}

static bool i2c_wbyte(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    if ((b >> i) & 1) sda_hi(); else sda_lo();
    i2c_dly(); scl_hi(); i2c_dly(); scl_lo(); i2c_dly();
  }
  sda_hi();  // release for ACK
  i2c_dly(); scl_hi(); i2c_dly();
  bool ack = (digitalRead(g_i2c_sda) == LOW);
  scl_lo(); i2c_dly();
  return ack;
}

static uint8_t i2c_rbyte(bool ack) {
  uint8_t v = 0;
  sda_hi();
  for (int i = 7; i >= 0; i--) {
    scl_hi(); i2c_dly();
    v = (uint8_t)((v << 1) | (digitalRead(g_i2c_sda) ? 1 : 0));
    scl_lo(); i2c_dly();
  }
  if (ack) sda_lo(); else sda_hi();
  scl_hi(); i2c_dly(); scl_lo(); i2c_dly();
  sda_hi();
  return v;
}

static bool cht_write_reg(uint8_t reg, const uint8_t *data, size_t len) {
  if (!i2c_start()) return false;
  if (!i2c_wbyte((uint8_t)(CHT_ADDR7 << 1))) { i2c_stop(); return false; }
  if (!i2c_wbyte(reg)) { i2c_stop(); return false; }
  for (size_t i = 0; i < len; i++) {
    if (!i2c_wbyte(data[i])) { i2c_stop(); return false; }
  }
  i2c_stop();
  return true;
}

static bool cht_read_reg(uint8_t reg, uint8_t *data, size_t len) {
  if (!i2c_start()) return false;
  if (!i2c_wbyte((uint8_t)(CHT_ADDR7 << 1))) { i2c_stop(); return false; }
  if (!i2c_wbyte(reg)) { i2c_stop(); return false; }
  i2c_stop();
  if (!i2c_start()) return false;
  if (!i2c_wbyte((uint8_t)((CHT_ADDR7 << 1) | 1))) { i2c_stop(); return false; }
  for (size_t i = 0; i < len; i++) {
    data[i] = i2c_rbyte(i != len - 1);
  }
  i2c_stop();
  return true;
}

// 16-bit register write (MSB first - CHT8310 all registers are 16-bit BE).
static bool cht_write_reg16(uint8_t reg, int16_t v) {
  const uint8_t d[2] = {(uint8_t)(((uint16_t)v >> 8) & 0xFF), (uint8_t)((uint16_t)v & 0xFF)};
  return cht_write_reg(reg, d, 2);
}

// bk_printf lives in the SDK's uart_pub.h, which only reaches this file via the
// BLE includes further down - declare it here first with the SDK's exact
// signature (the later declaration is then a harmless duplicate).
extern "C" void bk_printf(const char *fmt, ...);

#if CFG_SENSOR_PROBE
// -----------------------------------------------------------------------------
// Boot-time sensor probe v2. Multimeter on the physical board: CHT8310 SDA is
// on P22, SCL on P20 (confirmed), the lines idle HIGH (pull-ups present), yet
// the sensor does not ACK at any address -> it is almost certainly
// unpowered/held: battery boards commonly switch the sensor's VCC through a
// MOSFET whose gate sits on a GPIO. v2 drives every candidate pin in four modes
// (strong HIGH, strong LOW, weak pull-up, weak pull-down) while scanning the
// known pair, at a slower bit rate (weak pull-ups -> slow rise times at
// 100 kHz). Findings go to the SDK log UART; on success the same boot measures
// with the gate held exactly as found.
// -----------------------------------------------------------------------------
// the CBU's other actually-soldered GPIO pads (measured): gate candidates
static const uint8_t PROBE_PINS[] = {8, 9, 14, 15};
static const char *PROBE_MODE_NAMES[4] = {"OUT-HI", "OUT-LO", "PU", "PD"};

static bool probe_pair_idle_high(uint8_t sda, uint8_t scl) {
  pinMode(sda, INPUT_PULLUP);  // genuinely released: read what the bus says
  pinMode(scl, INPUT_PULLUP);
  delayMicroseconds(200);
  return digitalRead(sda) == HIGH && digitalRead(scl) == HIGH;
}

static bool probe_addr_ack(uint8_t a7) {
  if (!i2c_start()) return false;
  bool ack = i2c_wbyte((uint8_t)(a7 << 1));
  i2c_stop();
  return ack;
}

static bool probe_scan_has_40(uint8_t *first) {
  // scans 0x08..0x77 on the current pair; true if 0x40 ACKs
  bool got = false;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    if (probe_addr_ack(a)) {
      if (!got) {
        *first = a;
        got = true;
      }
      if (a == 0x40) return true;
    }
  }
  return false;
}

static void sensor_probe(void) {
  const int np = (int)(sizeof(PROBE_PINS) / sizeof(PROBE_PINS[0]));
  const uint8_t sda = CFG_PIN_SDA, scl = CFG_PIN_SCL;
  g_i2c_delay_us = 20;  // slow the bus: weak pull-ups rise slowly
  i2c_init_pins(sda, scl);

  if (!probe_pair_idle_high(sda, scl)) {
    bk_printf("cbu-th: PROBE baseline: P%u/P%u not idling high!\r\n",
              (unsigned)sda, (unsigned)scl);
  }
  uint8_t first = 0;
  if (probe_scan_has_40(&first)) {
    bk_printf("cbu-th: PROBE baseline SDA=P%u SCL=P%u: 0x40 present, no gate\r\n",
              (unsigned)sda, (unsigned)scl);
    i2c_init_pins(sda, scl);
    return;
  }
  bk_printf("cbu-th: PROBE baseline SDA=P%u SCL=P%u: no 0x40\r\n",
            (unsigned)sda, (unsigned)scl);

  for (uint8_t mode = 0; mode < 4; mode++) {
    for (int i = 0; i < np; i++) {
      uint8_t pin = PROBE_PINS[i];
      if (pin == sda || pin == scl) continue;
      gate_apply(pin, mode);
      delay(50);
      first = 0;
      if (probe_scan_has_40(&first)) {
        g_sensor_gate = (int8_t)pin;
        g_gate_drive = mode;
        gate_release(pin);  // released here; re-applied at measurement time
        i2c_init_pins(sda, scl);
        bk_printf("cbu-th: PROBE FOUND 0x40: gate=P%u mode=%s\r\n",
                  (unsigned)pin, PROBE_MODE_NAMES[mode]);
        return;
      }
      if (first != 0) {
        bk_printf("cbu-th: PROBE mode=%s pin=P%u: only ack 0x%02X\r\n",
                  PROBE_MODE_NAMES[mode], (unsigned)pin, (unsigned)first);
      }
      gate_release(pin);
    }
  }
  i2c_init_pins(sda, scl);  // restore the known-good pair
  bk_printf("cbu-th: PROBE: no gate found (kept SDA=P%u SCL=P%u)\r\n",
            (unsigned)g_i2c_sda, (unsigned)g_i2c_scl);
}
#endif  // CFG_SENSOR_PROBE

// one-shot measurement (OpenBeken-proven sequence on this exact device)
static bool cht_measure(float *t_c, float *rh_pct) {
  const uint8_t cfg[2] = {0x48, 0x80};   // shutdown + low power (~50 nA)
  const uint8_t trig[2] = {0x00, 0x00};  // one-shot trigger
  uint8_t b[2];

  if (!cht_write_reg(CHT_REG_CFG, cfg, 2)) return false;
  if (!cht_write_reg(CHT_REG_ONESHOT, trig, 2)) return false;
  delay(30);  // conversion time

  if (!cht_read_reg(CHT_REG_TEMP, b, 2)) return false;
  int16_t traw = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
  // datasheet: 13-bit measurement, >> 3, 0.03125 degC per LSB
  *t_c = (float)(traw >> 3) * 0.03125f;

  if (!cht_read_reg(CHT_REG_HUM, b, 2)) return false;
  uint16_t hraw = (uint16_t)((((uint16_t)b[0] << 8) | b[1]) & 0x7FFF);
  *rh_pct = ((float)hraw / 32768.0f) * 100.0f;
  return true;
}

#if CFG_ALERT_EN && CFG_ALERT_PIN >= 0
// ALERT-mode measurement: the sensor runs continuous conversions (reg 0x04),
// so both registers are always fresh; reading STATUS first releases the
// latched ALERT line (datasheet 1.2.1, interrupt mode is the POR default).
// No one-shot/shutdown dance here - continuous mode IS the alert engine.
static bool cht_measure_alert(float *t_c, float *rh_pct, uint8_t *status) {
  uint8_t b[2];

  if (!cht_read_reg(CHT_REG_STATUS, b, 2)) return false;
  *status = b[0];  // THA/TLA/HHA/HLA live in the HIGH byte (verified on hw:
                   // an alert wake reads "status raw 40 00" = THA set)
  bk_printf("cbu-th: status raw %02X %02X\r\n", (unsigned)b[0], (unsigned)b[1]);

  if (!cht_read_reg(CHT_REG_TEMP, b, 2)) return false;
  int16_t traw = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
  *t_c = (float)(traw >> 3) * 0.03125f;

  if (!cht_read_reg(CHT_REG_HUM, b, 2)) return false;
  uint16_t hraw = (uint16_t)((((uint16_t)b[0] << 8) | b[1]) & 0x7FFF);
  *rh_pct = ((float)hraw / 32768.0f) * 100.0f;
  return true;
}

// Program the alert window = [t - delta, t + delta] and (re)enable the ALERT
// output: CFG = {0x08 normal mode, 0x80 | POL<<5 | TEMP_ONLY<<3 | FQ<<1 | 1}.
// Thresholds use the same (deg/0.03125)<<3 signed 16-bit format as the data.
static void cht_alert_arm(float t_c) {
  int steps_hi = lroundf((t_c + g_cfg_hyst_c) * 32.0f);  // 1/0.03125 = 32
  int steps_lo = lroundf((t_c - g_cfg_hyst_c) * 32.0f);
  cht_write_reg16(CHT_REG_T_HL, (int16_t)((int32_t)steps_hi << 3));
  cht_write_reg16(CHT_REG_T_LL, (int16_t)((int32_t)steps_lo << 3));

  const uint8_t conf[2] = {
      0x08, (uint8_t)(0x80 | (0 << 5) /* POL = active low */ |
                      (1 << 3) /* SRC = temperature only */ |
                      (CFG_ALERT_FQ_MODE << 1) | 0x01)};
  cht_write_reg(CHT_REG_CFG, conf, 2);

  // Convert-rate write: {CR[2:0], 0x00} into reg 0x04 - the msb byte
  // position was confirmed on hardware (the one read-back catches unexpected
  // chip variants during bring-up of a ported board).
  const uint8_t rate[2] = {(uint8_t)g_cfg_rate, 0x00};
  cht_write_reg(CHT_REG_CRATE, rate, 2);
  uint8_t rb[2];
  if (cht_read_reg(CHT_REG_CRATE, rb, 2))
    bk_printf("cbu-th: rate set %d, reads back %02X %02X\r\n", (int)g_cfg_rate,
              (unsigned)rb[0], (unsigned)rb[1]);
}

// Pre-sleep ALERT hygiene, invoked via g_adv_started_hook so it overlaps the
// advertising window. HW-measured 2026-12-13: the ALERT pin only physically
// releases at the sensor's NEXT conversion, so at the 10 s sleep cadence the
// latch-clear + wait blocked the MCU ~9.1 s on every alert wake. Fix: switch
// conversions to 1 s just for the release, clear the latch, wait for the
// line (<=~1 s), then restore the sleep cadence.
static void cht_alert_presleep_hygiene(void) {
  const uint8_t rate_fast[2] = {0x04, 0x00};  // CR=100b -> 1 s conversions
  const uint8_t rate_norm[2] = {(uint8_t)g_cfg_rate, 0x00};
  cht_write_reg(CHT_REG_CRATE, rate_fast, 2);
  uint8_t st2[2];
  if (cht_read_reg(CHT_REG_STATUS, st2, 2))  // clears any latched ALERT
    bk_printf("cbu-th: pre-sleep status %02X %02X\r\n", (unsigned)st2[0],
              (unsigned)st2[1]);
  pinMode(CFG_ALERT_PIN, INPUT_PULLUP);
  // Cap at 1.5 s (75 x 20 ms): during aggressive warming the temperature can
  // outpace each fresh +-1 C window and the line legitimately stays low for
  // several cycles; each capped cycle reports a fresh value anyway.
  int waited = 0;
  while (digitalRead(CFG_ALERT_PIN) == 0 && waited < 75) {
    delay(20);
    waited++;
  }
  bk_printf("cbu-th: P7 release wait %d ms (level=%d)\r\n", waited * 20,
            digitalRead(CFG_ALERT_PIN));
  cht_write_reg(CHT_REG_CRATE, rate_norm, 2);  // restore sleep cadence
}
#endif  // CFG_ALERT_EN

static uint8_t bat_pct_from_mv(float v) {
  float p = (v - (float)CFG_BAT_PCT_MV0) /
            (float)(CFG_BAT_PCT_MV100 - CFG_BAT_PCT_MV0) * 100.0f;
  if (p < 0) p = 0;
  if (p > 100) p = 100;
  return (uint8_t)(p + 0.5f);
}

// Sample the battery ADC (settle throwaways + averaging) -> raw 0..1023.
static int bat_sample_raw(void) {
#if CFG_PIN_BAT >= 0
  // High-impedance dividers + the ADC sample capacitor settle slowly: take a
  // few throwaway samples, then average a batch of settled ones.
  for (int i = 0; i < 4; i++) {
    (void)analogRead(CFG_PIN_BAT);
    delay(2);
  }
  int raw = 0;
  for (int i = 0; i < 8; i++) {
    raw += analogRead(CFG_PIN_BAT);
    delay(2);
  }
  return (raw + 4) / 8;
#else
  return 0;
#endif
}

static void read_battery(uint16_t *mv, uint8_t *pct) {
  *mv = 0;
  *pct = 0;
#if CFG_PIN_BAT >= 0
  int raw = bat_sample_raw();
  float v = (float)raw * CFG_BAT_MV_PER_LSB;
  *mv = (uint16_t)(v + 0.5f);
  *pct = bat_pct_from_mv(v);
  Serial.printf("[cbu-th] bat: raw=%d  %d mV  %u%%\r\n", raw, (int)(v + 0.5f),
                (unsigned)*pct);
  bk_printf("cbu-th: bat raw=%d -> %d mV (%u%%)\r\n", raw, (int)(v + 0.5f),
            (unsigned)*pct);
#else
  (void)mv;
  (void)pct;
#endif
}

// ------------------------- BTHome v2 advertisement --------------------------
// Layout: Flags | Complete local name | Service data (16-bit UUID 0xFCD2)
// Service data: [len][0x16][D2 FC][devinfo=0x40][objects...]
// Object ids in ascending order (BTHome convention):
//   0x01 batt  uint8     0..100 %
//   0x02 temp  int16 LE  0.01 degC  (signed)
//   0x03 hum   uint16 LE 0.01 %
//   0x0C volt  uint16 LE 0.001 V
// Writes are bounds-checked against max_len; returns 0 if the packet would
// not fit (the worst case - 10-char name, all objects - is exactly 31 bytes,
// the BLE advertising payload limit, so keep the name cap in mind).
static size_t bthome_build_adv(uint8_t *o, size_t max_len, const char *name,
                               float t_c, float rh, bool have_env,
                               uint8_t batt_pct, uint16_t batt_mv) {
  size_t n = 0;
  size_t nl = strlen(name);
  size_t svc_payload = 1;  // device info byte
  if (batt_pct > 0 || batt_mv > 0) svc_payload += 2;
  if (have_env) svc_payload += 6;  // temp + hum objects
  if (batt_mv > 0) svc_payload += 3;
  if (3 + (2 + nl) + (4 + svc_payload) > max_len) return 0;  // no room

  // AD: Flags (LE General Discoverable + BR/EDR Not Supported)
  o[n++] = 0x02; o[n++] = 0x01; o[n++] = 0x06;

  // AD: Complete local name
  o[n++] = (uint8_t)(nl + 1); o[n++] = 0x09;
  memcpy(o + n, name, nl); n += nl;

  // AD: Service Data - 16-bit UUID
  size_t p = n + 4;  // payload starts after [len][0x16][uuid lo][uuid hi]
  size_t m = 0;
  o[p + m++] = BTHOME_DEVINFO;
  if (batt_pct > 0 || batt_mv > 0) {  // 0x01 battery %
    o[p + m++] = 0x01;
    o[p + m++] = batt_pct;
  }
  if (have_env) {  // 0x02 temperature + 0x03 humidity
    int16_t t100 = (int16_t)lroundf(t_c * 100.0f);
    uint16_t r100 = (uint16_t)lroundf(rh * 100.0f);
    o[p + m++] = 0x02;
    o[p + m++] = (uint8_t)(t100 & 0xFF);
    o[p + m++] = (uint8_t)((t100 >> 8) & 0xFF);
    o[p + m++] = 0x03;
    o[p + m++] = (uint8_t)(r100 & 0xFF);
    o[p + m++] = (uint8_t)((r100 >> 8) & 0xFF);
  }
  if (batt_mv > 0) {  // 0x0C voltage
    o[p + m++] = 0x0C;
    o[p + m++] = (uint8_t)(batt_mv & 0xFF);
    o[p + m++] = (uint8_t)((batt_mv >> 8) & 0xFF);
  }
  o[n] = (uint8_t)(1 + 2 + m);  // len = type + uuid + payload
  o[n + 1] = 0x16;
  o[n + 2] = BTHOME_UUID_LE_LO;
  o[n + 3] = BTHOME_UUID_LE_HI;
  n += 4 + m;
  return n;
}

static void log_hex(const char *tag, const uint8_t *d, size_t n) {
  Serial.printf("[cbu-th] %s (%u B):", tag, (unsigned)n);
  for (size_t i = 0; i < n; i++) Serial.printf(" %02X", d[i]);
  Serial.print("\r\n");
}

// ------------------------------ BLE transmit --------------------------------
// Beken BDK BLE 5.x advertising (framework-beken-bdk 3.0.78, ble_5_1).
// Bring-up follows ESPHome's production component for this same chip:
//   ble_set_notice_cb() + ble_entry()   (BDK ble_5_1/ble_main.c)
// Advertising then goes through the BDK app layer (ble_pub/app):
//   app_ble_get_idle_actv_idx_handle(ADV_ACTV)
//   bk_ble_adv_start(idx, &adv_param, cb)  // create + set data + start
//   bk_ble_adv_stop(idx, cb)
extern "C" {
#include "ble_api.h"  // pulls ble_api_5_x.h; ble_entry(), notice/adv API
#include "app_ble.h"  // app layer: activity slots, adv commands
// BLE TX power: the SDK keeps the active BLE power index in a global that
// the RF-switch paths re-apply on every WiFi<->BLE handover (ble_rf_port.c:
// ble_cal_set_txpwr(tx_pwr_idx)). We override it once after stack init.
extern uint8_t tx_pwr_idx;
extern void ble_cal_set_txpwr(uint8_t idx);
}

// --------------------- 24 h history log (userdata flash) -------------------
// One {t, temp, hum} sample is appended per wake. Two 4 KB sectors ping-pong
// (A = 0x1DC000, B = 0x1DE000, 511 samples each): when the active sector
// fills, the OTHER one - holding the older generation - is erased, gets
// generation + 1 and becomes active. A full sector of past data therefore
// always survives a rollover; the 24 h window never drops to empty.
// Samples are written sequentially into erased flash (no per-write erase).
// t_s estimates elapsed time across deep-sleep reboots: timer wakes add
// exactly sleep_s, alert/button wakes a nominal estimate (no readable RTC
// counter in LibreTiny - fine for a chart). Temp is stored as REPORTED
// (incl. the web-panel offset) so the graph matches BTHome/HA.
#define CFG_HISTORY_ADDR 0x1DC000u   // userdata, after the 4K settings sector
#define CFG_HISTORY_ADDR2 0x1DE000u  // second history sector (ping-pong)
#define CFG_HIST_MAX 511             // (4096 - 8) / 8
#define CFG_HIST_ALERT_EST_S 20u     // nominal spacing of alert-wake samples
#define CFG_HIST_MAGIC 0x474F4C43u   // 'CLOG'

typedef struct {
  uint32_t magic;
  uint32_t gen;  // generation: of the two valid sectors, higher = active
} cbu_hist_hdr_t;

typedef struct {
  uint32_t t_s;     // estimated seconds since the log started
  int16_t t_x100;   // reported temp, C x100
  uint16_t rh_x100; // humidity, % x100
} cbu_hist_sample_t;

static bool g_timer_wake = true;  // set in setup(); feeds the history clock

// Valid sample count of one sector (-1 = no log there). t_s is strictly
// increasing, so the first erased (0xFF) slot is found by binary search.
static int hist_sector_count(uint32_t addr, uint32_t *gen) {
  cbu_hist_hdr_t h;
  if (lt_flash_read(addr, (uint8_t *)&h, sizeof(h)) != sizeof(h) ||
      h.magic != CFG_HIST_MAGIC)
    return -1;
  *gen = h.gen;
  int lo = 0, hi = CFG_HIST_MAX;
  while (lo < hi) {
    int mid = (lo + hi) / 2;
    cbu_hist_sample_t s;
    lt_flash_read(addr + 8 + (uint32_t)mid * 8, (uint8_t *)&s, sizeof(s));
    if (s.t_s == 0xFFFFFFFFu)
      hi = mid;
    else
      lo = mid + 1;
  }
  return lo;
}

static uint32_t hist_sector_last_t(uint32_t addr, int count) {
  if (count <= 0) return 0;
  cbu_hist_sample_t s;
  lt_flash_read(addr + 8 + (uint32_t)(count - 1) * 8, (uint8_t *)&s, sizeof(s));
  return s.t_s;
}

static void hist_append(float t_c, float rh, bool have) {
  if (!have) return;
  uint32_t genA = 0, genB = 0;
  int nA = hist_sector_count(CFG_HISTORY_ADDR, &genA);
  int nB = hist_sector_count(CFG_HISTORY_ADDR2, &genB);
  if (nA < 0 && nB < 0) {
    // no log at all: start fresh in sector A
    lt_flash_erase_block(CFG_HISTORY_ADDR);
    cbu_hist_hdr_t h = {CFG_HIST_MAGIC, 1};
    lt_flash_write(CFG_HISTORY_ADDR, (const uint8_t *)&h, sizeof(h));
    nA = 0;
    genA = 1;
  }
  uint32_t act, alt, act_gen;
  int count;
  if (nA >= 0 && (nB < 0 || genA >= genB)) {
    act = CFG_HISTORY_ADDR;
    alt = CFG_HISTORY_ADDR2;
    count = nA;
    act_gen = genA;
  } else {
    act = CFG_HISTORY_ADDR2;
    alt = CFG_HISTORY_ADDR;
    count = nB;
    act_gen = genB;
  }
  if (count >= CFG_HIST_MAX) {
    // rollover: erase the OTHER sector (older data), give it the next
    // generation number and make it the active one. The previous active
    // sector keeps its full history - nothing drops to empty.
    lt_flash_erase_block(alt);
    cbu_hist_hdr_t h = {CFG_HIST_MAGIC, act_gen + 1};
    lt_flash_write(alt, (const uint8_t *)&h, sizeof(h));
    uint32_t tmp = act;
    act = alt;
    alt = tmp;
    count = 0;
  }
  uint32_t t_prev = hist_sector_last_t(act, count);
  if (count == 0) {
    // fresh sector: keep the timeline going from the older sector's last
    uint32_t gen_tmp = 0;
    int no = hist_sector_count(alt, &gen_tmp);
    uint32_t to = hist_sector_last_t(alt, no > 0 ? no : 0);
    if (to > t_prev) t_prev = to;
  }
  cbu_hist_sample_t s;
  s.t_s = t_prev + (g_timer_wake ? g_cfg_sleep_s : CFG_HIST_ALERT_EST_S);
  s.t_x100 = (int16_t)lroundf((t_c + g_cfg_toff) * 100.0f);
  s.rh_x100 = (uint16_t)lroundf(rh * 100.0f);
  if (lt_flash_write(act + 8 + (uint32_t)count * 8, (const uint8_t *)&s,
                     sizeof(s)) == sizeof(s))
    bk_printf("cbu-th: hist +%u s (n=%d) %.2f C %.1f %%\r\n",
              (unsigned)s.t_s, count + 1, (double)(t_c + g_cfg_toff),
              (double)rh);
}

// ---- OTA-confirm flag ------------------------------------------------------
// The OTA accept path writes 'COTA' + a hash of the CURRENT build timestamp
// into a scratch sector. The next boot blinks 5x and clears it ONLY when its
// own timestamp hash differs - i.e. the freshly applied image is really
// running. If the bootloader rejected the image (or power was lost before
// the reboot), the same build boots again, the hashes match, and no false
// confirmation is shown. (Firmware from before the fingerprint existed
// wrote only the magic, leaving prev_hash = 0xFF..FF - still a valid
// "different build booted" signal.)
#define CFG_OTAFLAG_ADDR 0x1DD000u  // userdata scratch sector (4K-aligned)
typedef struct {
  uint32_t magic;      // 'COTA'
  uint32_t prev_hash;  // crc32 of the build timestamp of the OLD build
} cbu_otaflag_t;

static void ota_confirm_check(void) {
  cbu_otaflag_t f;
  if (lt_flash_read(CFG_OTAFLAG_ADDR, (uint8_t *)&f, sizeof(f)) != sizeof(f) ||
      f.magic != 0x41544F43u)
    return;
  lt_flash_erase_block(CFG_OTAFLAG_ADDR);
  if (cbu_crc32((const uint8_t *)FW_BUILD_TS, strlen(FW_BUILD_TS)) !=
      f.prev_hash) {
    bk_printf("cbu-th: OTA image confirmed running (freshly applied)\r\n");
    led_msg_blinks(5);
  } else {
    bk_printf("cbu-th: OTA flag present but same build - image NOT applied\r\n");
  }
}

// SDK log channel: bk_printf() is declared by the SDK's own uart_pub.h, which
// reaches this file via app_ble.h -> rwip_config.h -> user_config.h. It writes
// to the same UART the Beken stack itself prints on ("gapm_cmp_evt" etc.),
// independent of LibreTiny's Serial/UART remapping.

static volatile bool g_ble_ready_evt = false;
static volatile int g_adv_status = -99;   // INIT_ADV chain result; -99 = never fired
static volatile int g_stop_status = -99;  // DEINIT_ADV chain result

// scan-report counters + buffers shared with the on-device RX/TX self-test
static volatile int g_rx_count = 0;
static volatile int g_rx_printed = 0;
static uint8_t g_test_adv[31];
static size_t g_test_adv_len = 0;
static bool g_env_ok = true;  // sensor read result this wake (LED verdict input)

static void ble_notice_handler(ble_notice_t notice, void *param) {
  if (notice == BLE_5_STACK_OK) {
    g_ble_ready_evt = true;
    return;
  }
  if (notice == BLE_5_REPORT_ADV && param != NULL) {
    // scan report (used by the on-device self-test); runs in the BLE task
    recv_adv_t *a = (recv_adv_t *)param;
    g_rx_count++;
    if (g_rx_printed < 40) {
      g_rx_printed++;
      bk_printf("cbu-th: RX %02X:%02X:%02X:%02X:%02X:%02X rssi %d len %u:",
                a->adv_addr[0], a->adv_addr[1],
                a->adv_addr[2], a->adv_addr[3], a->adv_addr[4], a->adv_addr[5],
                (int)(int8_t)a->rssi, (unsigned)a->data_len);
      int n = a->data_len > 12 ? 12 : a->data_len;
      for (int i = 0; i < n; i++) bk_printf(" %02X", a->data[i]);
      bk_printf("\r\n");
    }
    return;
  }
  // everything else (connect/disconnect/etc.) is ignored: we only advertise
}

// Callback semantics (app_ble.c: app_ble_next_operation): the app layer
// reports the CHAIN command (BLE_INIT_ADV=7 / BLE_DEINIT_ADV=8) with the
// final status once all sub-ops finished; param->cmd_idx is the activity
// index, NOT the GAPM opcode. Per-op codes only appear in the SDK's own
// "gapm_cmp_evt" prints: 0xA0 create, 0xA9 set-adv-data, 0xAA set-scan-rsp,
// 0xA4 start, 0xA5 stop, 0xA7 delete (verified on hardware 2026-12-12).
static void ble_cmd_done_cb(ble_cmd_t cmd, ble_cmd_param_t *param) {
  int st = param != NULL ? (int)param->status : -1;
  if (cmd == BLE_INIT_ADV) g_adv_status = st;
  if (cmd == BLE_DEINIT_ADV) g_stop_status = st;
  Serial.printf("[cbu-th] ble chain cmd %d, status %d\r\n", (int)cmd, st);
  bk_printf("cbu-th: ble chain cmd %d status %d\r\n", (int)cmd, st);
}

// ---- activity helpers (shared by the normal flow and the RX/TX test) -------
static bool ble_stack_up(void) {
  static bool up = false;
  if (up) return true;
  // one-time controller bring-up (runs exactly once per boot; every wake is a
  // full reboot from deep sleep)
  ble_set_notice_cb(ble_notice_handler);
  ble_entry();
  uint32_t t0 = millis();
  while (app_ble_env_state_get() != APP_BLE_READY && millis() - t0 < 1000) {
    delay(5);  // was 20: fine-grained readiness polling
  }
  if (!g_ble_ready_evt) {
    delay(100);  // give BLE_5_STACK_OK a last chance to land
  }
  // BLE TX power: effective value from the web-panel settings (0 = factory
  // cal). Set after stack init; the RF-switch code re-applies tx_pwr_idx on
  // every BLE burst.
  if (g_cfg_tx_idx > 0) {
    tx_pwr_idx = g_cfg_tx_idx;
    ble_cal_set_txpwr(tx_pwr_idx);
    bk_printf("cbu-th: BLE tx idx %d\r\n", (int)tx_pwr_idx);
  } else {
    bk_printf("cbu-th: BLE tx idx = factory cal\r\n");
  }
  Serial.printf("[cbu-th] ble state=%d evt=%d after %u ms\r\n",
                (int)app_ble_env_state_get(), (int)g_ble_ready_evt,
                (unsigned)(millis() - t0));
  bk_printf("cbu-th: ble state %d after %u ms\r\n",
            (int)app_ble_env_state_get(), (unsigned)(millis() - t0));
  up = true;
  return true;
}

static uint8_t ble_adv_activity_start(const uint8_t *adv, size_t len) {
  if (len > MAX_ADV_DATA_LEN) {
    Serial.printf("[cbu-th] adv too long (%u)\r\n", (unsigned)len);
    return 0xFF;
  }
  if (!ble_stack_up()) return 0xFF;
  uint8_t idx = app_ble_get_idle_actv_idx_handle(ADV_ACTV);
  if (idx == 0xFF) {
    Serial.printf("[cbu-th] no free BLE activity slot\r\n");
    return 0xFF;
  }

  struct adv_param p;
  memset(&p, 0, sizeof(p));
  memcpy(p.advData, adv, len);
  p.advDataLen = (uint8_t)len;

  // Non-empty scan response: bk_ble_adv_start's op mask ALWAYS issues
  // GAPM_SET_SCAN_RSP_DATA, and a 0-length payload is rejected (0x43).
  // Put the device name here (advertising packet keeps its own copy too).
  size_t nl = strlen(g_cfg_name);
  p.respData[0] = (uint8_t)(nl + 1);
  p.respData[1] = 0x09;  // Complete local name
  memcpy(&p.respData[2], g_cfg_name, nl);
  p.respDataLen = (uint8_t)(nl + 2);

  p.channel_map = 0x07;  // advertising channels 37 + 38 + 39
  p.interval_min = CFG_ADV_INTERVAL;  // 0.625 ms units (see config block)
  p.interval_max = CFG_ADV_INTERVAL;
  p.duration = 0;         // no auto-stop; we time the advertise window here
  // Scannable + connectable, exactly like Beken's own adv helper - required
  // for the SET_SCAN_RSP_DATA step to be accepted (see top-of-file notes).
  p.prop = (uint8_t)((1 << ADV_PROP_SCANNABLE_POS) | (1 << ADV_PROP_CONNECTABLE_POS));

  g_adv_status = -99;
  ble_err_t err = bk_ble_adv_start(idx, &p, ble_cmd_done_cb);
  Serial.printf("[cbu-th] adv start idx=%u err=%d\r\n", (unsigned)idx, (int)err);
  bk_printf("cbu-th: adv start idx=%u err=%d\r\n", (unsigned)idx, (int)err);
  if (err != ERR_SUCCESS) return 0xFF;
  return idx;
}

static void ble_adv_activity_stop(uint8_t idx) {
  led_set(false);
  if (idx == 0xFF) return;
  bk_ble_adv_stop(idx, ble_cmd_done_cb);
  delay(25);  // let the stop command settle (was 50)
}

static uint8_t ble_scan_activity_start(void) {
  if (!ble_stack_up()) return 0xFF;
  uint8_t idx = app_ble_get_idle_actv_idx_handle(SCAN_ACTV);
  if (idx == 0xFF) {
    bk_printf("cbu-th: no free scan activity slot\r\n");
    return 0xFF;
  }
  struct scan_param s;
  memset(&s, 0, sizeof(s));
  s.filter_en = 0;
  s.channel_map = 0x07;
  s.interval = 0xA0;  // 100 ms (0.625 ms units)
  s.window = 0x50;    // 50 ms
  ble_err_t err = bk_ble_scan_start(idx, &s, ble_cmd_done_cb);
  bk_printf("cbu-th: scan start idx=%u err=%d\r\n", (unsigned)idx, (int)err);
  return err == ERR_SUCCESS ? idx : 0xFF;
}

static void ble_scan_activity_stop(uint8_t idx) {
  if (idx == 0xFF) return;
  bk_ble_scan_stop(idx, ble_cmd_done_cb);
  delay(50);
}

// ---- normal per-wake flow ---------------------------------------------------
// Optional hook that runs right after advertising is LIVE. Its runtime is
// overlapped with the advertising window (taken off the remaining delay), so
// e.g. the CHT8310 alert hygiene no longer extends the wake by ~1 s.
static void (*g_adv_started_hook)(void) = NULL;

static void ble_tx_bthome(const uint8_t *adv, size_t len) {
  uint32_t t_start = millis();
  uint8_t idx = ble_adv_activity_start(adv, len);
  if (idx == 0xFF) {
    led_error();  // three fast flashes: adv failed to launch
    return;
  }

  if (g_adv_started_hook != NULL) {
    g_adv_started_hook();
    g_adv_started_hook = NULL;
  }
  int remain = (int)g_cfg_adv_ms - (int)(millis() - t_start);
  if (remain > 0) delay((uint32_t)remain);  // keep the full window
  led_set(false);

  // Verdict from the async chain callback (fired during the window):
  if (g_adv_status == 0 && g_env_ok) {
    Serial.printf("[cbu-th] ADV OK (%u ms window)\r\n", (unsigned)g_cfg_adv_ms);
    bk_printf("cbu-th: ADV OK\r\n");
    // Single short blink = data transmitted (chosen signature)
    led_set(true);
    delay(CFG_LED_ON_MS);
    led_set(false);
  } else {
    Serial.printf("[cbu-th] ADV chain status %d env_ok=%d\r\n", (int)g_adv_status,
                  (int)g_env_ok);
    bk_printf("cbu-th: ADV chain status %d env_ok=%d\r\n", (int)g_adv_status,
              (int)g_env_ok);
    led_error();  // three fast flashes = something is wrong
  }

  ble_adv_activity_stop(idx);
  Serial.printf("[cbu-th] adv stop status %d\r\n", (int)g_stop_status);
  bk_printf("cbu-th: adv stop status %d\r\n", (int)g_stop_status);
}

#if CFG_RXTEST
// -----------------------------------------------------------------------------
// A/B RF test v3 (2026-12-13): does BLE advertising actually radiate without
// the WiFi subsystem initialized on this SDK? Pattern observed so far: the
// WiFi-first build was seen on air instantly; the pure-BLE builds were never
// seen (3 different scans + a phone app). One boot now does both:
//   ADV A: advertise 8 s, WiFi never touched        (LED: 1 blink before)
//   WIFI:  STA mode + network scan                  (logged)
//   ADV B: advertise 8 s again with WiFi up         (LED: 3 blinks before)
// Correlate with tools/diag.py (serial + BLE advert logger on one timeline).
// -----------------------------------------------------------------------------
static void rxtest_run(void) {
  if (!ble_stack_up()) {
    bk_printf("cbu-th: RXTEST: stack bring-up failed\r\n");
    return;
  }

  // Phase markers: watch the LED count = phase number, and read the power
  // meter per phase (A: expected silent / B: on air 60 mA / C: the money test).

  // ---- Phase A: advertise with NO WiFi ever touched (LED: 1 blink) ----------
  bk_printf("cbu-th: === PHASE A: adv, no WiFi (8 s) ===\r\n");
  led_blink(1);
  uint8_t aidx = ble_adv_activity_start(g_test_adv, g_test_adv_len);
  if (aidx != 0xFF) {
    uint32_t t0 = millis();
    while (g_adv_status == -99 && (millis() - t0) < 3000) delay(20);
    bk_printf("cbu-th: A adv chain status=%d after %u ms\r\n",
              (int)g_adv_status, (unsigned)(millis() - t0));
  }
  delay(8000);
  ble_adv_activity_stop(aidx);
  bk_printf("cbu-th: === PHASE A done ===\r\n");
  delay(500);

  // ---- Phase B: WiFi STA up, then advertise (LED: 2 blinks) -----------------
  bk_printf("cbu-th: === PHASE B: WiFi STA up, adv (8 s) ===\r\n");
  WiFi.mode(WIFI_STA);
  delay(800);
  led_blink(2);
  aidx = ble_adv_activity_start(g_test_adv, g_test_adv_len);
  if (aidx != 0xFF) {
    uint32_t t0 = millis();
    while (g_adv_status == -99 && (millis() - t0) < 3000) delay(20);
    bk_printf("cbu-th: B adv chain status=%d after %u ms\r\n",
              (int)g_adv_status, (unsigned)(millis() - t0));
  }
  delay(8000);
  ble_adv_activity_stop(aidx);
  bk_printf("cbu-th: === PHASE B done ===\r\n");
  delay(500);

  // ---- Phase C (MONEY TEST): WiFi OFF after the bring-up, then advertise ----
  bk_printf("cbu-th: === PHASE C: WiFi OFF then adv (8 s) ===\r\n");
  WiFi.mode(WIFI_OFF);
  delay(500);
  led_blink(3);
  aidx = ble_adv_activity_start(g_test_adv, g_test_adv_len);
  if (aidx != 0xFF) {
    uint32_t t0 = millis();
    while (g_adv_status == -99 && (millis() - t0) < 3000) delay(20);
    bk_printf("cbu-th: C adv chain status=%d after %u ms\r\n",
              (int)g_adv_status, (unsigned)(millis() - t0));
  }
  delay(8000);
  ble_adv_activity_stop(aidx);
  bk_printf("cbu-th: === PHASE C done ===\r\n");
}
#endif

// ------------------------------ OTA mode ------------------------------------
#if CFG_OTA_EN
// Web page: raw-body upload via fetch() - no multipart parsing on the device.
static const char OTA_HTML[] =
    "<!doctype html><html><head><meta charset=utf-8><title>CBU-TH OTA</title>"
    "</head><body style='font-family:sans-serif;max-width:32em;margin:2em auto'>"
    "<h2>CBU-TH firmware update</h2>"
    "<p>Pick the PlatformIO <b>firmware.uf2</b> and upload. The device writes "
    "it to the bootloader staging area and reboots.</p>"
    "<input type=file id=f accept='.uf2'>"
    "<button onclick=up()>Upload</button><p id=s></p>"
    "<script>async function up(){const b=document.getElementById('f').files[0];"
    "if(!b){return;}const el=document.getElementById('s');"
    "el.textContent='uploading '+b.size+' bytes...';"
    "try{const r=await fetch('/ota',{method:'POST',body:b});"
    "el.textContent=await r.text();}catch(e){el.textContent=''+e;}}</script>"
    "<h3>Settings</h3>"
    "<div>BLE TX power (0=factory cal, 79=max): "
    "<input id=tx type=range min=0 max=79 step=1 style='width:140px' "
    "oninput=txo.textContent=tx.value> <b id=txo>-</b></div>"
    "<div>Poll interval (s): <input id=sl type=number min=60 max=86400 "
    "step=60 style='width:90px'></div>"
    "<div>Alert hysteresis (C): <input id=hy type=range min=0.2 max=5 "
    "step=0.1 style='width:140px' oninput=hyo.textContent=hy.value> "
    "<b id=hyo>-</b></div>"
    "<div>Adv window (ms): <input id=aw type=number min=200 max=5000 "
    "step=50 style='width:80px'></div>"
    "<div>Conversion rate: <select id=rt>"
    "<option value=0>120 s</option><option value=1>60 s</option>"
    "<option value=2>10 s</option><option value=3>5 s</option>"
    "<option value=4>1 s</option><option value=5>500 ms</option>"
    "<option value=6>250 ms</option><option value=7>125 ms</option>"
    "</select></div>"
    "<div>Temp offset (C): <input id=to type=range min=-5 max=5 "
    "step=0.1 style='width:140px' oninput=too.textContent=to.value> "
    "<b id=too>-</b></div>"
    "<div>BLE name (10 chars max, A-Z 0-9 - _): "
    "<input id=nm maxlength=10 size=10 style='width:90px'></div>"
    "<div>LED blinks: <input id=le type=checkbox></div>"
    "<button onclick=sv()>Save</button> <span id=sc></span> "
    "<button onclick=rb()>Reboot now</button> "
    "<button id=rsb onclick=rs()>Reset settings</button>"
    "<p id=vi style='font:12px monospace;color:#888'>-</p>"
    "<script>async function ld(){try{const g=(i)=>document.getElementById(i);"
    "const j=await(await fetch('/config')).json();g('tx').value=j.tx;"
    "g('txo').textContent=j.tx;g('sl').value=j.sleep;g('hy').value=j.hyst;"
    "g('hyo').textContent=j.hyst;g('to').value=j.toff;g('too').textContent=j.toff;"
    "g('aw').value=j.adv;g('rt').value=j.rate;"
    "g('nm').value=j.name;g('le').checked=!!j.led;g('vi').textContent="
    "'fw '+j.fw+(j.stored?' (stored)':' (defaults)');}catch(e){}}ld();"
    "async function sv(){const g=(i)=>document.getElementById(i);const r="
    "await fetch('/config?tx='+g('tx').value+'&sleep='+g('sl').value"
    "+'&hyst='+g('hy').value+'&toff='+g('to').value+'&led='+(g('le').checked?1:0)"
    "+'&adv='+g('aw').value+'&rate='+g('rt').value+'&name='+g('nm').value);"
    "g('sc').textContent=await r.text();"
    "setTimeout(()=>g('sc').textContent='',5000);}"
    "function rb(){location='/reboot';}"
    "function rs(){const b=document.getElementById('rsb');"
    "if(b.dataset.c){location='/reset';return;}"
    "b.dataset.c=1;b.textContent='tap again to confirm';"
    "setTimeout(()=>{delete b.dataset.c;b.textContent='Reset settings';},4000);}"
    "</script>"
    "<p id=d style='font:12px monospace;color:#666'>diag...</p>"
    "<script>setInterval(async()=>{try{const j=await(await fetch('/diag')).json();"
    "document.getElementById('d').textContent="
    "(j.temp<-999?'T --':'T '+(j.temp/100).toFixed(1)+' C / '+((j.hum/100)|0)+' %')"
    "+' | rate r'+j.rate+' | bat raw '+j.raw+' -> '+j.mv"
    "+' mV ('+j.pct+'%) | heap '+j.heap+' | txidx '+j.txidx"
    "+' | cal '+(j.calok?'ok':'BAD');}catch(e){}},1500);</script>"
    "<h3>History (last 24 h)</h3>"
    "<canvas id=c width=320 height=120 style='border:1px solid #ccc;width:100%;max-width:340px'></canvas>"
    "<p id=hx style='font:12px monospace;color:#888'>loading...</p>"
    "<script>async function hg(){try{const j=await(await fetch('/history')).json();"
    "const el=document.getElementById('hx');"
    "if(!j.n){el.textContent='no samples yet - one is added every wake';return;}"
    "const x=document.getElementById('c').getContext('2d');x.clearRect(0,0,320,120);"
    "const d=j.d,n=d.length;let tmin=1e9,tmax=0,tlo=1e9,thi=-1e9,hlo=1e9,hhi=-1e9;"
    "for(const s of d){if(s[0]<tmin)tmin=s[0];if(s[0]>tmax)tmax=s[0];"
    "if(s[1]<tlo)tlo=s[1];if(s[1]>thi)thi=s[1];if(s[2]<hlo)hlo=s[2];if(s[2]>hhi)hhi=s[2];}"
    "const X=v=>3+312*(v-tmin)/Math.max(1,tmax-tmin);"
    "x.lineWidth=2;x.strokeStyle='#c33';x.beginPath();"
    "d.forEach((s,i)=>{const px=X(s[0]),py=115-110*(s[1]-tlo)/Math.max(1,thi-tlo);"
    "i?x.lineTo(px,py):x.moveTo(px,py);});x.stroke();"
    "x.strokeStyle='#36c';x.beginPath();"
    "d.forEach((s,i)=>{const px=X(s[0]),py=115-110*(s[2]-hlo)/Math.max(1,hhi-hlo);"
    "i?x.lineTo(px,py):x.moveTo(px,py);});x.stroke();"
    "el.textContent='red '+((tlo/100).toFixed(1))+'..'+((thi/100).toFixed(1))+' C | blue '+"
    "((hlo/100)|0)+'..'+((hhi/100)|0)+' % | '+n+' pts | '+((tmax/3600).toFixed(1))+' h';"
    "}catch(e){document.getElementById('hx').textContent=''+e;}}hg();</script>"
    "</body></html>";

// Button trigger: held (active-low) for CFG_OTA_HOLD_MS => OTA mode.
// LED language (designed 2026-12-13):
//   while counting down  -> steady 1 Hz pulses ("tick ... tick ...")
//   hold complete        -> FAST flashing (while still held) = "release me"
//   released             -> 3 quick blinks (ack), then OTA AP comes up
//   released early       -> FADE OUT = "not OTA - normal cycle" (unique)
// Full OTA feedback language: ~20 Hz busy flicker while receiving upload;
// 5 blinks = accepted (staged, rebooting); 3 flashes = rejected; and at the
// next boot 5 blinks again ONLY if the freshly applied image is running
// (via the 'COTA' scratch flag - see ota_confirm_check).
// A short press is NOT OTA: released early -> normal cycle ("report now").
static bool ota_button_held(void) {
#if CFG_OTA_BTN_PIN >= 0
  pinMode(CFG_OTA_BTN_PIN, INPUT_PULLUP);
  delay(3);
  if (digitalRead(CFG_OTA_BTN_PIN) != LOW) return false;
  uint32_t t0 = millis();
  uint32_t last_tick = 0;
  while (millis() - t0 < CFG_OTA_HOLD_MS) {
    delay(10);
    if (digitalRead(CFG_OTA_BTN_PIN) != LOW) {
      bk_printf("cbu-th: button short-press -> normal cycle\r\n");
      led_fade_out();  // unique "not OTA" signature: fades to dark
      return false;
    }
    if (millis() - last_tick >= 1000) {  // steady 1 Hz "counting" pulse
      last_tick = millis();
      led_set_force(true);
      delay(60);
      led_set_force(false);
    }
  }
  // Hold complete: fast flash while the button is still down = "release me".
  // Release proceeds immediately; a stuck button proceeds too after 20 s.
  bk_printf("cbu-th: hold complete -> release the button\r\n");
  uint32_t t_rel = millis();
  while (digitalRead(CFG_OTA_BTN_PIN) == LOW &&
         millis() - t_rel < 20000) {
    led_set_force(true);
    delay(60);
    led_set_force(false);
    delay(140);  // ~5 Hz combined cadence
  }
  led_set(false);
  led_msg_blinks(3);  // countable acknowledgement before the OTA AP bring-up
  return true;
#else
  return false;
#endif
}

// Captive portal: a tiny UDP DNS responder that answers EVERY A query with
// the AP's own IP. Combined with the 302 redirects in ota_http_client() this
// makes phones/laptops pop the "Sign in to network" sheet automatically when
// they join the open AP (Apple /hotspot-detect.html, Android /generate_204,
// Windows /connecttest.txt all get redirected to our page).
static WiFiUDP g_captive_dns;

// The IP the captive-portal DNS/redirects should point at: the AP address
// normally, or the static STA address if the AP fallback path was used
// (both are set in ota_mode_run).
static uint32_t g_ota_ip = 0xC0A80401u;  // 192.168.4.1

static void ota_captive_dns_poll(void) {
  int sz = (int)g_captive_dns.parsePacket();
  if (sz <= 0) return;
  static uint8_t req[512];
  if (sz > (int)sizeof(req)) sz = (int)sizeof(req);
  int n = g_captive_dns.read(req, (size_t)sz);
  if (n < 12) return;
  uint16_t qd = (uint16_t)((req[4] << 8) | req[5]);
  if (qd < 1) return;
  // Walk to the end of the first question's QNAME.
  int q = 12;
  while (q < n && req[q] != 0) {
    if (q + req[q] + 1 > n) return;  // malformed
    q += req[q] + 1;
  }
  if (q + 5 > n) return;
  uint16_t qtype = (uint16_t)((req[q + 1] << 8) | req[q + 2]);
  if (qtype != 1) return;  // only A queries need answering
  static uint8_t resp[512];
  int p = q + 5;
  if (p + 16 > (int)sizeof(resp)) return;
  memcpy(resp, req, (size_t)p);
  resp[2] = 0x81;  // flags: standard response, recursion available
  resp[3] = 0x80;  // rcode NOERROR
  resp[6] = 0;
  resp[7] = 1;  // ANCOUNT = 1
  resp[8] = 0;
  resp[9] = 0;  // NSCOUNT
  resp[10] = 0;
  resp[11] = 0;                     // ARCOUNT
  resp[p++] = 0xC0; resp[p++] = 0x0C;   // answer name = ptr to question
  resp[p++] = 0x00; resp[p++] = 0x01;   // type A
  resp[p++] = 0x00; resp[p++] = 0x01;   // class IN
  resp[p++] = 0x00; resp[p++] = 0x00;
  resp[p++] = 0x00; resp[p++] = 0x3C;   // ttl 60 s
  resp[p++] = 0x00; resp[p++] = 0x04;   // rdlength
  resp[p++] = (uint8_t)(g_ota_ip >> 24);
  resp[p++] = (uint8_t)(g_ota_ip >> 16);
  resp[p++] = (uint8_t)(g_ota_ip >> 8);
  resp[p++] = (uint8_t)g_ota_ip;
  g_captive_dns.beginPacket(g_captive_dns.remoteIP(), g_captive_dns.remotePort());
  g_captive_dns.write(resp, (size_t)p);
  g_captive_dns.endPacket();
}

// Case-insensitive prefix test (HTTP header names are case-insensitive).
static bool starts_with_ci(const String &s, const char *pfx) {
  size_t n = strlen(pfx);
  if (s.length() < n) return false;
  for (size_t i = 0; i < n; i++) {
    char a = s[i], b = pfx[i];
    if (a >= 'A' && a <= 'Z') a += 32;
    if (b >= 'A' && b <= 'Z') b += 32;
    if (a != b) return false;
  }
  return true;
}

// Minimal query-string value reader for the tiny web endpoints
// (e.g. "GET /config?tx=79&sleep=3600&hyst=0.5 HTTP/1.1").
static String req_param_str(const String &req, const char *key) {
  int p = req.indexOf(key);
  if (p < 0) return String();
  p += (int)strlen(key);
  int e = p;
  while (e < (int)req.length() && req[e] != '&' && req[e] != ' ') e++;
  return req.substring(p, e);
}

// LED feedback state for an in-flight OTA upload (busy flicker).
static uint32_t g_ota_led_t = 0;
static bool g_ota_led_s = false;

// Serve one HTTP request; POST /ota streams the body into lt_ota (which
// routes the UF2's device:download blocks to the 0x12A000 staging area).
static void ota_http_client(WiFiClient &c) {
  String req_line;
  long content_len = -1;
  uint32_t t0 = millis();
  while (millis() - t0 < 5000) {
    if (!c.available()) {
      delay(2);
      continue;
    }
    String line = c.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) break;  // end of headers
    if (req_line.length() == 0) {
      req_line = line;
    } else if (starts_with_ci(line, "content-length:")) {
      content_len = line.substring(15).toInt();
    }
    t0 = millis();
  }
  bk_printf("cbu-th: HTTP '%s' len=%ld\r\n", req_line.c_str(), content_len);

  if (req_line.startsWith("GET /history")) {
    // Stream the flash history as JSON: {"n":N,"d":[[dt,temp_x100,hum_x100],...]}
    // Only the last 24 h are emitted, ascending in time, dt relative to the
    // first sample. Sector order comes from the generation headers, so the
    // ping-pong rollover stays transparent.
    uint32_t genA = 0, genB = 0;
    int nA = hist_sector_count(CFG_HISTORY_ADDR, &genA);
    int nB = hist_sector_count(CFG_HISTORY_ADDR2, &genB);
    uint32_t addrs[2];
    int counts[2];
    int ns = 0;
    if (nA >= 0 && nB >= 0) {
      if (genA <= genB) {  // A is the older generation
        addrs[0] = CFG_HISTORY_ADDR; counts[0] = nA;
        addrs[1] = CFG_HISTORY_ADDR2; counts[1] = nB;
      } else {
        addrs[0] = CFG_HISTORY_ADDR2; counts[0] = nB;
        addrs[1] = CFG_HISTORY_ADDR; counts[1] = nA;
      }
      ns = 2;
    } else if (nA >= 0) {
      addrs[0] = CFG_HISTORY_ADDR; counts[0] = nA; ns = 1;
    } else if (nB >= 0) {
      addrs[0] = CFG_HISTORY_ADDR2; counts[0] = nB; ns = 1;
    }
    if (ns == 2 && counts[0] == 0) {  // empty older sector: drop it
      addrs[0] = addrs[1]; counts[0] = counts[1]; ns = 1;
    }
    uint32_t t_last = 0;
    for (int k = ns - 1; k >= 0; k--)
      if (counts[k] > 0) {
        t_last = hist_sector_last_t(addrs[k], counts[k]);
        break;
      }
    uint32_t t_start = (t_last > 86400u) ? t_last - 86400u : 0;
    int starts[2] = {0, 0};
    // Per sector: binary search for the first sample >= t_start. The newer
    // ping-pong sector can hold more than 24 h by itself (high wake rates),
    // so searching it too is required for a correct window.
    for (int k = 0; k < ns; k++) {
      if (counts[k] <= 0) continue;
      int lo = 0, hi = counts[k];
      while (lo < hi) {
        int mid = (lo + hi) / 2;
        cbu_hist_sample_t s;
        lt_flash_read(addrs[k] + 8 + (uint32_t)mid * 8, (uint8_t *)&s,
                      sizeof(s));
        if (s.t_s >= t_start)
          hi = mid;
        else
          lo = mid + 1;
      }
      starts[k] = lo;
    }
    int total = 0;
    for (int k = 0; k < ns; k++) total += counts[k] - starts[k];
    c.print("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
            "Cache-Control: no-store\r\nConnection: close\r\n\r\n{\"n\":");
    char buf[64];
    snprintf(buf, sizeof(buf), "%d,\"d\":[", total);
    c.print(buf);
    bool have_first = false;
    bool need_comma = false;
    uint32_t t0 = 0;
    for (int k = 0; k < ns; k++) {
      for (int i = starts[k]; i < counts[k]; i++) {
        cbu_hist_sample_t s;
        lt_flash_read(addrs[k] + 8 + (uint32_t)i * 8, (uint8_t *)&s,
                      sizeof(s));
        if (!have_first) {
          t0 = s.t_s;
          have_first = true;
        }
        snprintf(buf, sizeof(buf), "%s[%u,%d,%d]", need_comma ? "," : "",
                 (unsigned)(s.t_s - t0), (int)s.t_x100, (int)s.rh_x100);
        c.print(buf);
        need_comma = true;
      }
    }
    c.print("]}");
    return;
  }

  if (req_line.startsWith("GET /diag")) {
    // Live diagnostics JSON (polled by the OTA page): battery raw+mV+%,
    // heap, uptime, active BLE TX index, and a smoke-test read of the RF
    // calibration area @0x1D0000 (a valid cal TLV starts with "TLV\0").
    int raw = bat_sample_raw();
    float v = (float)raw * CFG_BAT_MV_PER_LSB;
    uint8_t cal[16];
    uint32_t got_cal = lt_flash_read(0x1D0000, cal, sizeof(cal));
    char hex[sizeof(cal) * 2 + 1];
    for (unsigned i = 0; i < sizeof(cal); i++)
      snprintf(hex + i * 2, 3, "%02x", cal[i]);
    bool cal_ok = (got_cal == sizeof(cal)) && cal[0] == 0x54 &&
                  cal[1] == 0x4C && cal[2] == 0x56 && cal[3] == 0x00;
    float live_t = 0, live_rh = 0;
    bool live_ok = cht_measure(&live_t, &live_rh);
    int ltemp = live_ok ? (int)lroundf((live_t + g_cfg_toff) * 100.0f) : -30000;
    int lhum = live_ok ? (int)lroundf(live_rh * 100.0f) : -30000;
    char macs[20];
    WiFi.macAddress().toCharArray(macs, sizeof(macs));
    char json[384];
    snprintf(json, sizeof(json),
             "{\"raw\":%d,\"mv\":%d,\"pct\":%u,\"heap\":%u,\"up\":%u,"
             "\"txidx\":%u,\"calok\":%s,\"cal\":\"%s\",\"fw\":\"%s\","
             "\"mac\":\"%s\",\"temp\":%d,\"hum\":%d,\"rate\":%u,\"adv\":%u}",
             raw, (int)(v + 0.5f), (unsigned)bat_pct_from_mv(v),
             (unsigned)lt_heap_get_free(), (unsigned)(millis() / 1000),
             (unsigned)g_cfg_tx_idx, cal_ok ? "true" : "false", hex,
             FW_BUILD_TS, macs, ltemp, lhum,
             (unsigned)g_cfg_rate, (unsigned)g_cfg_adv_ms);
    c.print("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
            "Cache-Control: no-store\r\nConnection: close\r\n\r\n");
    c.print(json);
    return;
  }

  if (req_line.startsWith("GET /config")) {
    // /config (no query) = read current values; ?tx=&sleep=&hyst= = save.
    int qpos = req_line.indexOf('?');
    if (qpos > 0) {
      String v;
      v = req_param_str(req_line, "tx=");
      if (v.length()) {
        long t = v.toInt();
        if (t >= 0 && t <= 79) g_cfg_tx_idx = (uint8_t)t;
      }
      v = req_param_str(req_line, "sleep=");
      if (v.length()) {
        long t = v.toInt();
        if (t >= 60 && t <= 86400) g_cfg_sleep_s = (uint32_t)t;
      }
      v = req_param_str(req_line, "hyst=");
      if (v.length()) {
        float t = v.toFloat();
        if (t >= 0.2f && t <= 5.0f) g_cfg_hyst_c = t;
      }
      v = req_param_str(req_line, "toff=");
      if (v.length()) {
        float t = v.toFloat();
        if (t >= -5.0f && t <= 5.0f) g_cfg_toff = t;
      }
      v = req_param_str(req_line, "led=");
      if (v.length()) g_cfg_led = v.toInt() != 0;
      v = req_param_str(req_line, "name=");
      if (v.length()) {
        memset(g_cfg_name, 0, sizeof(g_cfg_name));
        int n = 0;
        for (int i = 0; i < (int)v.length() && n < 10; i++) {
          char ch = v[i];
          if ((ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') ||
              (ch >= '0' && ch <= '9') || ch == '-' || ch == '_')
            g_cfg_name[n++] = ch;
        }
        if (n == 0) memcpy(g_cfg_name, CFG_ADV_NAME, strlen(CFG_ADV_NAME) + 1);
      }
      v = req_param_str(req_line, "adv=");
      if (v.length()) {
        long t = v.toInt();
        if (t >= 200 && t <= 5000) g_cfg_adv_ms = (uint16_t)t;
      }
      v = req_param_str(req_line, "rate=");
      if (v.length()) {
        long t = v.toInt();
        if (t >= 0 && t <= 7) g_cfg_rate = (uint8_t)t;
      }
      bool saved = cbu_settings_save();
      bk_printf("cbu-th: config %s tx=%u sleep=%u hyst=%.2f\r\n",
                saved ? "saved" : "SAVE FAILED", (unsigned)g_cfg_tx_idx,
                (unsigned)g_cfg_sleep_s, (double)g_cfg_hyst_c);
      c.print("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n"
              "Cache-Control: no-store\r\nConnection: close\r\n\r\n");
      c.print(saved ? "saved - applies from next wake (or press Reboot now)"
                    : "SAVE FAILED (flash write error)");
      return;
    }
    char json[288];
    snprintf(json, sizeof(json),
             "{\"tx\":%u,\"sleep\":%u,\"hyst\":%.2f,\"toff\":%.2f,\"led\":%u,"
             "\"adv\":%u,\"rate\":%u,\"name\":\"%s\",\"fw\":\"%s\","
             "\"stored\":%s}",
             (unsigned)g_cfg_tx_idx, (unsigned)g_cfg_sleep_s,
             (double)g_cfg_hyst_c, (double)g_cfg_toff,
             (unsigned)(g_cfg_led ? 1 : 0), (unsigned)g_cfg_adv_ms,
             (unsigned)g_cfg_rate, g_cfg_name,
             FW_BUILD_TS, g_cfg_stored ? "true" : "false");
    c.print("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n"
            "Cache-Control: no-store\r\nConnection: close\r\n\r\n");
    c.print(json);
    return;
  }

  if (req_line.startsWith("GET /reset")) {
    // Clear stored settings -> back to the compile-time defaults.
    lt_flash_erase_block(CFG_SETTINGS_ADDR);
    g_cfg_tx_idx = CFG_BLE_TX_IDX;
    g_cfg_sleep_s = CFG_SLEEP_SECONDS;
    g_cfg_hyst_c = CFG_ALERT_DELTA_C;
    g_cfg_toff = 0.0f;
    g_cfg_led = true;
    g_cfg_adv_ms = CFG_ADV_MS;
    g_cfg_rate = CFG_ALERT_RATE_CODE;
    memset(g_cfg_name, 0, sizeof(g_cfg_name));
    strncpy(g_cfg_name, CFG_ADV_NAME, sizeof(g_cfg_name) - 1);
    g_cfg_stored = false;
    bk_printf("cbu-th: /reset - settings cleared\r\n");
    c.print("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n"
            "Connection: close\r\n\r\nsettings cleared - returning..."
            "<meta http-equiv=refresh content='2;url=/'>");
    return;
  }

  if (req_line.startsWith("GET /reboot")) {
    // Leave OTA mode immediately; the normal cycle reboots with the fresh
    // settings applied.
    c.print("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n"
            "Connection: close\r\n\r\nrebooting into normal mode now...");
    c.flush();
    bk_printf("cbu-th: /reboot requested\r\n");
    delay(500);
    lt_reboot();
  }

  if (!req_line.startsWith("POST /ota") || content_len <= 0) {
    // Serve the portal page for "/", but 302-redirect everything else to it:
    // that is what makes the OS connectivity probes (Apple hotspot-detect,
    // Android generate_204, Windows connecttest) pop the captive-portal
    // sheet on freshly joined phones/laptops.
    bool is_root = req_line.startsWith("GET / H") || req_line == "GET /";
    if (is_root) {
      c.print("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nConnection: close\r\n\r\n");
      c.print(OTA_HTML);
    } else {
      char loc[96];
      snprintf(loc, sizeof(loc),
               "HTTP/1.1 302 Found\r\nLocation: http://%u.%u.%u.%u/\r\n"
               "Content-Length: 0\r\nConnection: close\r\n\r\n",
               (unsigned)(g_ota_ip >> 24), (unsigned)((g_ota_ip >> 16) & 0xFF),
               (unsigned)((g_ota_ip >> 8) & 0xFF), (unsigned)(g_ota_ip & 0xFF));
      c.print(loc);
    }
    return;
  }

  lt_ota_ctx_t ctx;
  lt_ota_begin(&ctx, (size_t)content_len);
  static uint8_t buf[1024];
  long got = 0;
  uint32_t last = millis();
  while (got < content_len) {
    int avail = c.available();
    if (avail <= 0) {
      if (millis() - last > 20000) break;  // stalled client
      delay(2);
      continue;
    }
    size_t want = (size_t)avail;
    if (want > sizeof(buf)) want = sizeof(buf);
    int n = c.read(buf, want);
    if (n <= 0) continue;
    size_t w = lt_ota_write(&ctx, buf, (size_t)n);
    got += (long)w;
    last = millis();
    // Fast busy-flicker while receiving (~20 Hz, rate-limited to stay visible).
    if (millis() - g_ota_led_t > 25) {
      g_ota_led_t = millis();
      g_ota_led_s = !g_ota_led_s;
      led_set_force(g_ota_led_s);
    }
    if (w != (size_t)n) break;
    if (got && (got & 0x1FFFF) == 0)
      bk_printf("cbu-th: OTA %ld/%ld\r\n", got, content_len);
  }

  int uf2_err = (int)ctx.error;        // lt_ota_end() clears the context
  size_t written = ctx.bytes_written;  // 0 for non-UF2 bodies (wrong file!)
  bool ok = (got == content_len) && (written > 0) &&
            (ctx.error <= UF2_ERR_IGNORE);
  bool activated = lt_ota_end(&ctx);  // frees ctx; boot-side activation
  ok = ok && activated;

  if (ok) {
    bk_printf("cbu-th: OTA OK (%ld bytes) -> reboot\r\n", got);
    c.print("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\n"
            "OK: firmware written, rebooting now...");
    c.flush();
    // Deferred confirmation: flag the NEXT boot to blink the OK pattern. The
    // flag carries a hash of THIS build's timestamp so the next boot can
    // prove a DIFFERENT (freshly applied) build booted - a rejected image
    // or a power loss before the reboot cannot fake the confirmation.
    lt_flash_erase_block(CFG_OTAFLAG_ADDR);
    cbu_otaflag_t of;
    of.magic = 0x41544F43u; /* 'COTA' */
    of.prev_hash =
        cbu_crc32((const uint8_t *)FW_BUILD_TS, strlen(FW_BUILD_TS));
    lt_flash_write(CFG_OTAFLAG_ADDR, (const uint8_t *)&of, sizeof(of));
    led_set(false);
    led_msg_blinks(5);  // accepted: five countable blinks, then it reboots
    delay(500);
    lt_reboot();
  } else {
    char msg[128];
    if (written == 0)
      snprintf(msg, sizeof(msg),
               "FAILED: no firmware data in upload (%ld bytes, wrong file?)",
               got);
    else
      snprintf(msg, sizeof(msg),
               "FAILED: wrote %ld/%ld (uf2 data %u B), uf2 err %d", got,
               content_len, (unsigned)written, uf2_err);
    bk_printf("cbu-th: OTA %s\r\n", msg);
    c.print("HTTP/1.1 500 Internal Error\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\n");
    c.print(msg);
    led_set(false);
    led_msg_blinks(3);  // rejected: three countable blinks
  }
}

// Stall watchdog: if the OTA flow blocks (e.g., a hanging SDK AP-start), a
// low-priority task reboots the chip after ~30 s without progress, so the
// device can never get stuck during an OTA session.
static volatile uint32_t g_ota_progress = 0;
static bool task_created = false;
extern "C" int rtos_create_thread(void **thread, unsigned char priority,
                                  const char *name, void (*func)(void *),
                                  unsigned stack_size, void *arg);


static void ota_stall_task(void *arg) {
  (void)arg;
  uint32_t last = 0;
  int same = 0;
  for (;;) {
    delay(500);
    if (g_ota_progress == last) {
      if (++same >= 60) {
        bk_printf("cbu-th: OTA stall watchdog -> reboot\r\n");
        delay(50);
        lt_reboot();
      }
    } else {
      same = 0;
      last = g_ota_progress;
    }
  }
}

// OTA mode: WiFi AP + HTTP uploader, 1 Hz LED heartbeat, auto-exit window.
static void ota_mode_run(void) {
  Serial.printf("\r\n[cbu-th] ===== OTA MODE =====\r\n"
                " WiFi '%s' (%s), captive portal, page http://192.168.4.1/\r\n",
                CFG_OTA_AP_SSID,
                CFG_OTA_AP_PASS[0] ? CFG_OTA_AP_PASS : "OPEN - no password");
  Serial.flush();
  bk_printf("cbu-th: OTA mode up, window %u s, heap %u\r\n",
            (unsigned)CFG_OTA_WINDOW_S, (unsigned)lt_heap_get_free());

  if (!task_created) {
    task_created = true;
    g_ota_progress++;
    if (rtos_create_thread(NULL, 6, "otastall", ota_stall_task, 1024, NULL) != 0)
      bk_printf("cbu-th: stall watchdog task FAILED to start\r\n");
  }

#if CFG_OTA_AP_TRY
  // Canonical AP-only sequence, mirroring ESPHome (which is proven to host
  // AP-only mode on this chip): clean state -> mode(AP) -> static AP config
  // -> yield -> softAP. (The old "crashes" here were a bench power brownout
  // under WLAN TX, not SDK code - see above.)
  bk_printf("cbu-th: clean state: mode(OFF)...\r\n");
  Serial.flush();
  WiFi.mode(WIFI_OFF);
  delay(50);
  g_ota_progress++;
  bk_printf("cbu-th: AP attempt: mode(AP)...\r\n");
  Serial.flush();
  bool mode_ok = WiFi.mode(WIFI_AP);
  delay(100);
  g_ota_progress++;
  bk_printf("cbu-th: mode(AP) ret=%d heap %u\r\n", (int)mode_ok,
            (unsigned)lt_heap_get_free());
  Serial.flush();
  bool cfg_ok = WiFi.softAPConfig(IPAddress(192, 168, 4, 1),
                                  IPAddress(192, 168, 4, 1),
                                  IPAddress(255, 255, 255, 0));
  g_ota_progress++;
  bk_printf("cbu-th: softAPConfig ret=%d\r\n", (int)cfg_ok);
  Serial.flush();
  delay(1);  // yield (as ESPHome does)
  g_ota_progress++;
  // 2026-12-13 root cause of ALL prior softAP "crashes": a marginal 3.3 V
  // bench stabilizer browned out under WLAN TX bursts (~300 mA peaks). The
  // SDK path itself is fine (bisect build proved ap vif + beacon start).
  bk_printf("cbu-th: calling softAP...\r\n");
  Serial.flush();
  bool ap_ok = WiFi.softAP(CFG_OTA_AP_SSID,
                           CFG_OTA_AP_PASS[0] ? CFG_OTA_AP_PASS : NULL, 1,
                           false, 4);
  g_ota_progress++;
  bk_printf("cbu-th: softAP ret=%d heap %u\r\n", (int)ap_ok,
            (unsigned)lt_heap_get_free());
  Serial.flush();
#else
  bool ap_ok = false;
  bk_printf("cbu-th: AP host disabled (CFG_OTA_AP_TRY=0) -> STA join\r\n");
  Serial.flush();
#endif

  if (ap_ok) {
    IPAddress apip = WiFi.softAPIP();
    g_ota_ip = ((uint32_t)apip[0] << 24) | ((uint32_t)apip[1] << 16) |
               ((uint32_t)apip[2] << 8) | (uint32_t)apip[3];
    bk_printf("cbu-th: AP up, IP %u.%u.%u.%u\r\n", (unsigned)apip[0],
              (unsigned)apip[1], (unsigned)apip[2], (unsigned)apip[3]);
    Serial.flush();
  } else {
    // STA join on a known network with a STATIC IP, so the OTA page is
    // always at http://CFG_OTA_STA_IP_A..D/ - works with any router or phone
    // hotspot, nothing to rename (iOS-friendly).
    bk_printf("cbu-th: joining '%s' at static %u.%u.%u.%u...\r\n",
              CFG_OTA_STA_SSID, CFG_OTA_STA_IP_A, CFG_OTA_STA_IP_B,
              CFG_OTA_STA_IP_C, CFG_OTA_STA_IP_D);
    Serial.flush();
    WiFi.mode(WIFI_STA);
    delay(100);
    WiFi.config(IPAddress(CFG_OTA_STA_IP_A, CFG_OTA_STA_IP_B, CFG_OTA_STA_IP_C,
                          CFG_OTA_STA_IP_D),
                IPAddress(CFG_OTA_STA_IP_A, CFG_OTA_STA_IP_B, CFG_OTA_STA_IP_C, 1),
                IPAddress(255, 255, 255, 0));
    WiFi.begin(CFG_OTA_STA_SSID, CFG_OTA_STA_PASS);
    uint32_t t1 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t1 < 30000) {
      delay(250);
      g_ota_progress++;
    }
    IPAddress lip = WiFi.localIP();
    bk_printf("cbu-th: STA status %d IP %u.%u.%u.%u (heap %u)\r\n",
              (int)WiFi.status(), (unsigned)lip[0], (unsigned)lip[1],
              (unsigned)lip[2], (unsigned)lip[3], (unsigned)lt_heap_get_free());
    if (WiFi.status() == WL_CONNECTED) {
      g_ota_ip = ((uint32_t)lip[0] << 24) | ((uint32_t)lip[1] << 16) |
                 ((uint32_t)lip[2] << 8) | (uint32_t)lip[3];
      Serial.printf("[cbu-th] OTA page ready: http://%u.%u.%u.%u/\r\n",
                    (unsigned)lip[0], (unsigned)lip[1], (unsigned)lip[2],
                    (unsigned)lip[3]);
      Serial.flush();
    }
  }

  WiFiServer server(80);
  server.begin();
  g_captive_dns.begin(53);  // captive-portal DNS: every A query -> our IP

  uint32_t t0 = millis();
  uint32_t last_beat = 0;
  while (millis() - t0 < (uint32_t)CFG_OTA_WINDOW_S * 1000UL) {
    g_ota_progress++;  // keep the stall watchdog fed
    uint32_t now = millis();
    if (now - last_beat >= 1000) {
      last_beat = now;
      led_set_force(true);
      delay(80);
      led_set_force(false);
    }
    ota_captive_dns_poll();
    WiFiClient c = server.available();
    if (c) {
      ota_http_client(c);
      c.stop();
    }
    delay(5);
  }
  bk_printf("cbu-th: OTA window expired -> reboot to normal mode\r\n");
  Serial.flush();
  delay(200);
  lt_reboot();
}

// Called once per boot, before anything else. Never returns on trigger.
static void ota_boot_check(void) {
  bk_printf("cbu-th: OTA check (force=%d, btn=P%d)\r\n", CFG_OTA_FORCE,
            CFG_OTA_BTN_PIN);
#if CFG_OTA_FORCE
  bk_printf("cbu-th: CFG_OTA_FORCE -> OTA mode\r\n");
  ota_mode_run();
#endif
  if (ota_button_held()) {
    bk_printf("cbu-th: button held %u ms -> OTA mode\r\n",
              (unsigned)CFG_OTA_HOLD_MS);
    ota_mode_run();
  }
}
#endif  // CFG_OTA_EN

// ---------------------------------- main ------------------------------------
void setup() {
  Serial.begin(115200);
  delay(15);  // UART/adapter settle (was 40)
  cbu_settings_apply();  // load web-panel settings from userdata flash

#if CFG_PIN_LED >= 0
  pinMode(CFG_PIN_LED, OUTPUT);
#endif

#if CFG_OTA_EN
  ota_confirm_check();  // 5 blinks if we just booted from an OTA apply
  ota_boot_check();  // may enter OTA mode and never return
#endif

  lt_reboot_reason_t rr = lt_get_reboot_reason();
  // Wake-cause label: verified on hardware that a genuine ALERT-pin wake
  // reports NOT as SLEEP_GPIO(8) but as POWER(2) or UNKNOWN-ish(7) on this
  // SDK -- only the RTC timer wake reliably reports SLEEP_RTC(9). So: 9 =
  // scheduled refresh, anything else = assume an alert/irregular wake.
  g_timer_wake = (rr == REBOOT_REASON_SLEEP_RTC);
  // No boot blink: the LED stays silent until data is sent (single short
  // blink) or something failed (three fast flashes) - chosen 2026-12-13.
  Serial.printf("\r\n[cbu-th] boot (reboot reason %d%s), BTHome v2 UUID FCD2\r\n",
                (int)rr, g_timer_wake ? " timer" : " (alert/reset?)");
  bk_printf("cbu-th: boot, reboot reason %d\r\n", (int)rr);

#if CFG_WIFI_BRINGUP
  // The shared 2.4 GHz front-end only radiates BLE once the WiFi subsystem has
  // been initialized (A/B proven 2026-12-13). Even better: the gate stays
  // LATCHED after a bring-up - it persists across deep-sleep reboots - so the
  // WiFi radio never has to stay ON while we advertise. Prime it cheaply:
  // STA mode on, brief settle, radio back OFF. We never connect to anything.
  // (Result: BLE advertising with zero WiFi-radio draw during the window.)
  // Timings tuned down from 300/200 ms on 2026-12-13 (verified on air).
  WiFi.mode(WIFI_STA);
  delay(CFG_WIFI_PRIME_MS);
  WiFi.mode(WIFI_OFF);
  delay(CFG_WIFI_PRIME_OFF_MS);
#endif

  i2c_init();

#if CFG_SENSOR_PROBE
  sensor_probe();  // may re-point g_i2c_sda/g_i2c_scl and set g_sensor_gate
#endif

  // sanity probe: who answers on the bus?
  i2c_start();
  bool present = i2c_wbyte((uint8_t)(CHT_ADDR7 << 1));
  i2c_stop();
  Serial.printf("[cbu-th] CHT83xx @0x40: %s\r\n", present ? "present" : "MISSING");

  uint8_t idb[2] = {0, 0};
  if (cht_read_reg(CHT_REG_ID, idb, 2)) {
    Serial.printf("[cbu-th] sensor id 0x%04X\r\n", ((unsigned)idb[0] << 8) | idb[1]);
  }

  float t_c = 0, rh = 0;
#if CFG_ALERT_EN && CFG_ALERT_PIN >= 0
  uint8_t alert_status = 0;  // CHT8310 status bits (read also releases ALERT)
#endif
  if (g_sensor_gate >= 0) {
    gate_apply((uint8_t)g_sensor_gate, g_gate_drive);  // power the sensor up
    delay(50);
  }
#if CFG_ALERT_EN && CFG_ALERT_PIN >= 0
  bool have_env = cht_measure_alert(&t_c, &rh, &alert_status);
  if (!have_env) {
    have_env = cht_measure_alert(&t_c, &rh, &alert_status);  // one retry
  }
#else
  bool have_env = cht_measure(&t_c, &rh);
  if (!have_env) {
    have_env = cht_measure(&t_c, &rh);  // one retry
  }
#endif
  g_env_ok = have_env;  // feeds the LED verdict in ble_tx_bthome
  if (have_env) {
    int t100 = (int)lroundf(t_c * 100.0f);
    int r100 = (int)lroundf(rh * 100.0f);
    Serial.printf("[cbu-th] temp=%s%d.%02d C  hum=%d.%02d %%\r\n",
                  t100 < 0 ? "-" : "", abs(t100) / 100, abs(t100 % 100),
                  r100 / 100, abs(r100 % 100));
  } else {
    Serial.printf("[cbu-th] sensor read FAILED\r\n");
  }
  if (g_sensor_gate >= 0) {
    gate_release((uint8_t)g_sensor_gate);  // power the sensor back down
  }
  bk_printf("cbu-th: sensor %s (SDA=P%u SCL=P%u)\r\n", have_env ? "ok" : "FAILED",
            (unsigned)g_i2c_sda, (unsigned)g_i2c_scl);

#if CFG_ALERT_EN && CFG_ALERT_PIN >= 0
  // Log the ALERT state, then re-arm the window around the FRESH reading so
  // the sensor only wakes us again after >= CFG_ALERT_DELTA_C of movement.
  // The resting state uses the internal pull-up: P7 has no effective
  // external pull-up on this board (the line floats low without one).
  pinMode(CFG_ALERT_PIN, INPUT_PULLUP);
  delay(2);
  bk_printf("cbu-th: ALERT P%d level=%d status=0x%02X\r\n", CFG_ALERT_PIN,
            (int)digitalRead(CFG_ALERT_PIN), (unsigned)alert_status);
  if (have_env) {
    // Arm the new window around the fresh reading. The latch-clear + release
    // wait happen LATER (sleep section, after advertising) with a temporarily
    // fast conversion rate - see that block for the HW-measured reasoning.
    cht_alert_arm(t_c);
    bk_printf("cbu-th: alert armed: window %.2f..%.2f C, rate %d, FQ %d\r\n",
              (double)(t_c - g_cfg_hyst_c), (double)(t_c + g_cfg_hyst_c),
              g_cfg_rate, CFG_ALERT_FQ_MODE);
  } else {
    bk_printf("cbu-th: alert NOT armed (sensor read failed)\r\n");
  }
#endif

  uint16_t batt_mv = 0;
  uint8_t batt_pct = 0;
  read_battery(&batt_mv, &batt_pct);

  g_test_adv_len = bthome_build_adv(g_test_adv, sizeof(g_test_adv), g_cfg_name,
                                    t_c + g_cfg_toff, rh, have_env, batt_pct,
                                    batt_mv);
  log_hex("BTHome adv", g_test_adv, g_test_adv_len);
  bk_printf("cbu-th: adv payload (%u B):", (unsigned)g_test_adv_len);
  for (size_t i = 0; i < g_test_adv_len; i++) bk_printf(" %02X", g_test_adv[i]);
  bk_printf("\r\n");

#if CFG_RXTEST
  rxtest_run();
#else
#if CFG_ALERT_EN && CFG_ALERT_PIN >= 0
  // Alert hygiene runs INSIDE the advertising window (see hook definition),
  // so alert-triggered wakes take no longer than periodic ones.
  g_adv_started_hook = have_env ? cht_alert_presleep_hygiene : NULL;
#endif
  if (g_test_adv_len)
    ble_tx_bthome(g_test_adv, g_test_adv_len);  // normal per-wake window
  else
    bk_printf("cbu-th: adv build overflow - nothing sent\r\n");
#endif

  led_set(false);  // LED off (active-low board: HIGH = dark)
#if CFG_PIN_LED >= 0
  pinMode(CFG_PIN_LED, INPUT);  // release the pin: LED stays dark in deep sleep
#endif
  hist_append(t_c, rh, have_env);  // 24 h flash history (radio now idle)
  Serial.printf("[cbu-th] deep sleep %u s\r\n", (unsigned)g_cfg_sleep_s);
  Serial.flush();

  // UNIT BUG FIXED 2026-12-12: lt_deep_sleep_config_timer() takes MILLISECONDS
  // (verified against ESPHome deep_sleep_bk72xx.cpp, which passes us/1000).
  // The original code passed seconds, so the device only slept 30-60 ms and
  // rebooted continuously (~46 mA average nuking the battery).
  // GPIO wake sources while sleeping (both active-low on this board):
  // P7 = CHT8310 ALERT, P14 = pair button (also "press to report now").
  // Internal pull-ups: build31 proved the board has no effective external
  // pull on P7; NOT using keep_floating (that floats the pad -> instant-wake
  // loops). The RTC timer always stays armed as the safety refresh.
  {
    uint32_t wake_map = 0;
#if CFG_ALERT_EN && CFG_ALERT_PIN >= 0 && CFG_ALERT_WAKE_GPIO
    pinMode(CFG_ALERT_PIN, INPUT_PULLUP);
    wake_map |= (1UL << CFG_ALERT_PIN);
#endif
#if CFG_OTA_EN && CFG_OTA_BTN_WAKE && CFG_OTA_BTN_PIN >= 0
    pinMode(CFG_OTA_BTN_PIN, INPUT_PULLUP);
    wake_map |= (1UL << CFG_OTA_BTN_PIN);
#endif
    lt_deep_sleep_config_timer((uint32_t)g_cfg_sleep_s * 1000u);
    if (wake_map) {
      lt_deep_sleep_config_gpio(wake_map, /*on_high=*/ false);
      bk_printf("cbu-th: sleep %u s + GPIO wake mask 0x%X\r\n",
                (unsigned)g_cfg_sleep_s, (unsigned)wake_map);
    } else {
      bk_printf("cbu-th: sleep %u s (RTC only)\r\n", (unsigned)g_cfg_sleep_s);
    }
  }
  // Definitive per-cycle active-phase measurement (boot -> about to sleep).
  bk_printf("cbu-th: active phase total %u ms\r\n", (unsigned)millis());
  // Let BOTH UART paths physically drain before deep sleep kills the clocks;
  // otherwise the last line sits in the FIFO and drains at the NEXT wake,
  // making the log look like a long active phase (diag timeline artifact).
  Serial.flush();
  delay(30);  // SDK UART FIFO drain (~10 chars/ms @115200; was 80)
  lt_deep_sleep_enter();

  // not reached; RTC wake reboots the chip
  while (1) delay(1000);
}

void loop() {}
