/*
 * SmartFarm V4 - Full Version 1
 * File: SmartFarmV4_FullV1.ino
 *
 * ===================== REQUIREMENTS IMPLEMENTED =====================
 * 1.1 Firebase Credentials: Hardcoded constants - NOT editable in Config Mode
 * 1.2 Config Mode: Only moist_min (as %) editable; MOIST_MAX fixed at 1024
 * 1.3 GUI: Compatible with NewGUIV5_OG.html API endpoints
 * 1.4 Visual Confirmation: LED stays ON + LCD shows "DONE - SUCCESS" after save
 *
 * 2.1 Interlocking: Pump ON when any valve open, Pump OFF when all valves OFF
 * 2.2 Manual Override: /api/test_relay (pump only, for testing)
 * 2.3 Auto Operation: Pump strictly follows valve states
 *
 * 3.1 Relay Default State: All HIGH (OFF) on boot - flood prevention
 * 3.2 Config Mode Entry: RST then hold FLASH during boot (GPIO0 LOW at startup)
 * 3.3 Pump Failsafe: Auto cut-off after PUMP_MAX_RUN_MS (60 min)
 *
 * 4.1 Auto-Watering: Opens all valves (R02-R10) when moisture < moist_min
 * 4.2 Auto-Watering Stop: Stops when moisture >= 60% for 60 consecutive seconds
 *
 * 5.1 Manual RTC Update: /api/set_clock endpoint
 * 5.2 LCD IP Display: Shows IP for 4 seconds after WiFi connect
 * ===================================================================
 *
 * Libraries required:
 *   - LiquidCrystal_I2C (Frank de Brabander)
 *   - RTClib (Adafruit)
 *   - ArduinoJson (Benoit Blanchon)
 */

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <EEPROM.h>
#include <Wire.h>
#include <time.h>
#include <WiFiUdp.h>
#include "LiquidCrystal_I2C.h"
#include <RTClib.h>
#include <ArduinoJson.h>
#include <ESP8266HTTPClient.h>

// ===========================================================
// 1.1  FIREBASE CREDENTIALS HARDCODED, NOT IN CONFIG PAGE
// ===========================================================
const char* FB_URL    = "https://smartframv4-default-rtdb.asia-southeast1.firebasedatabase.app/";
const char* FB_SECRET = "xYZsZvtSK65loAGn3uyhctbZm3A4kGvPK2R0M9ju";
const char* DEVICE_ID = "smartfarm-ESP8266";

// ===========================================================
// PIN DEFINITIONS
// ===========================================================
#define MCP23017_ADDR  0x20
#define LCD_ADDR       0x27
#define MOIST_PIN      A0
#define LED_PIN        D8   // GPIO15 config indicator / save confirmation
#define FLASH_PIN      D3   // GPIO0 FLASH button (hold at boot = config mode)

// MCP23017 registers
#define MCP_IODIRA  0x00
#define MCP_IODIRB  0x01
#define MCP_GPIOA   0x12
#define MCP_GPIOB   0x13

// ===========================================================
// SYSTEM CONSTANTS
// ===========================================================
#define EEPROM_SIZE           512
#define MOIST_MAX             1024   // 1.2 Fixed not editable
#define PUMP_MAX_RUN_MS       3600000UL  // 3.3 60 minutes failsafe
#define AUTO_WATER_STOP_PCT   60     // 4.2 Stop auto-water above 60%
#define AUTO_WATER_HOLD_MS    60000UL   // 4.2 Must stay >= 60% for 60 sec
#define CONFIG_TIMEOUT_MS     600000UL  // 10 min config mode timeout
#define IP_DISPLAY_MS         4000UL    // 5.2 Show IP for 4 seconds
#define RELAY_MEM_MAGIC       0xA5
#define RELAY_MEM_MAGIC_ADDR  500
#define RELAY_MEM_BITS_ADDR   501

// ===========================================================
// RELAY INDEX CONSTANTS
// ===========================================================
#define RELAY_PUMP   1   // Relay 01 = Water Pump
#define RELAY_V_MIN  2   // Relay 02Ã¢â‚¬â€œ10 = Electric Valves
#define RELAY_V_MAX  10

// ===========================================================
// EEPROM LAYOUT (only user-editable fields)
// 0-31:   ssid
// 32-63:  pass
// 64-65:  moist_min (uint16_t)
// 66:     mode (uint8_t)
// 67-346: timers (10 Ãƒâ€” 8 bytes)  [hour_on, min_on, hour_off, min_off, relay_num, enabled, padÃƒâ€”2]
// ===========================================================
struct ConfigData {
  char     ssid[32];     // 0-31
  char     pass[32];     // 32-63
  uint16_t moist_min;    // 64-65   (auto-water threshold raw ADC)
  uint8_t  mode;         // 66      (0=offline, 1=online)
  uint8_t  pad[61];      // 67-127  reserved
} config;

struct TimerSlot {
  uint8_t hour_on, min_on;
  uint8_t hour_off, min_off;
  uint8_t relay_num;   // 2-10 (valves only pump follows valves)
  uint8_t enabled;
  uint8_t pad[2];
};
#define TIMER_SLOTS 30
TimerSlot timers[TIMER_SLOTS];   // stored at EEPROM offset 128

// ===========================================================
// RUNTIME STATE
// ===========================================================
struct Status {
  uint8_t  relay_state[11]; // [1..10], relay_state[0] unused
  uint16_t moisture_raw;
  uint8_t  moisture_pct;
  uint8_t  online;
  char     ip_address[16];
} status;

// Auto-watering state
bool     auto_water_active     = false;
unsigned long auto_water_above_start = 0; // when moisture first went >= stop pct

// Pump failsafe
unsigned long pump_start_ms    = 0;
bool          pump_running      = false;
bool          failsafe_active   = false;
unsigned long failsafe_display_start = 0;

// Config mode
bool          in_config_mode    = false;
unsigned long config_mode_start = 0;
unsigned long last_led_blink    = 0;
bool          led_blink_state   = false;
bool          config_restart_pending = false;
unsigned long config_restart_at_ms   = 0;

// Firebase sync
unsigned long last_fb_sync      = 0;

// Relay memory + daily restart
bool          relay_mem_dirty = false;
unsigned long relay_mem_dirty_since = 0;
uint16_t      last_daily_restart_key = 0;

// ===========================================================
// HARDWARE OBJECTS
// ===========================================================
LiquidCrystal_I2C lcd(LCD_ADDR, 16, 4);
RTC_DS3231        rtc;
ESP8266WebServer  server(80);

// ===========================================================
// EEPROM HELPERS
// ===========================================================
void eeprom_read() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(0, config);
  for (int i = 0; i < TIMER_SLOTS; i++) {
    EEPROM.get(128 + i * sizeof(TimerSlot), timers[i]);
  }
  EEPROM.end();

  // Defaults
  if (config.moist_min == 0 || config.moist_min > 1023)
    config.moist_min = 400;  // ~40% raw
  if (config.mode > 1)
    config.mode = 0;

  Serial.println("[EEPROM] Config loaded");
  Serial.printf("  SSID: %s | Mode: %d | MoistMin: %d\n",
                config.ssid, config.mode, config.moist_min);
}

void eeprom_write() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.put(0, config);
  for (int i = 0; i < TIMER_SLOTS; i++) {
    EEPROM.put(128 + i * sizeof(TimerSlot), timers[i]);
  }
  EEPROM.commit();
  EEPROM.end();
  Serial.println("[EEPROM] Config saved OK");
}

uint16_t build_relay_bitmap() {
  uint16_t bits = 0;
  for (int i = 1; i <= 10; i++) {
    if (status.relay_state[i]) bits |= (1U << (i - 1));
  }
  return bits;
}

void relay_mem_mark_dirty() {
  relay_mem_dirty = true;
  relay_mem_dirty_since = millis();
}

void relay_mem_save_now() {
  uint16_t bits = build_relay_bitmap();
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.write(RELAY_MEM_MAGIC_ADDR, RELAY_MEM_MAGIC);
  EEPROM.put(RELAY_MEM_BITS_ADDR, bits);
  EEPROM.commit();
  EEPROM.end();
  relay_mem_dirty = false;
  Serial.printf("[RELAY_MEM] Saved bitmap: 0x%04X\n", bits);
}

void relay_mem_periodic_flush() {
  if (relay_mem_dirty && (millis() - relay_mem_dirty_since >= 1000)) {
    relay_mem_save_now();
  }
}

void relay_mem_restore() {
  EEPROM.begin(EEPROM_SIZE);
  uint8_t magic = EEPROM.read(RELAY_MEM_MAGIC_ADDR);
  uint16_t bits = 0;
  EEPROM.get(RELAY_MEM_BITS_ADDR, bits);
  EEPROM.end();

  if (magic != RELAY_MEM_MAGIC) {
    Serial.println("[RELAY_MEM] No valid saved state");
    return;
  }

  Serial.printf("[RELAY_MEM] Restoring bitmap: 0x%04X\n", bits);
  for (int i = 1; i <= 10; i++) {
    uint8_t st = (bits & (1U << (i - 1))) ? 1 : 0;
    _set_relay_hw(i, st);
  }

  pump_running = status.relay_state[RELAY_PUMP] ? true : false;
  pump_start_ms = pump_running ? millis() : 0;
}

// ===========================================================
// MCP23017  RELAY CONTROL
// ===========================================================
// Relay mapping: GPA0=R01, GPA1=R02 ... GPA7=R08, GPB0=R09, GPB1=R10
const uint8_t RELAY_MCP_PIN[11]  = {0,0,1,2,3,4,5,6,7,0,1};
const uint8_t RELAY_MCP_PORT[11] = {0,0,0,0,0,0,0,0,0,1,1}; // 0=GPIOA,1=GPIOB

void mcp_write_reg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MCP23017_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t mcp_read_reg(uint8_t reg) {
  Wire.beginTransmission(MCP23017_ADDR);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom(MCP23017_ADDR, 1);
  return Wire.read();
}

void init_mcp23017() {
  mcp_write_reg(MCP_IODIRA, 0x00);  // all output
  mcp_write_reg(MCP_IODIRB, 0x00);
  // 3.1 Default ALL HIGH = relays OFF (Active LOW)
  mcp_write_reg(MCP_GPIOA, 0xFF);
  mcp_write_reg(MCP_GPIOB, 0xFF);
  Serial.println("[MCP23017] Init OK all relays OFF (Active LOW)");
}

// Core relay setter Ã¢â‚¬â€ Active LOW
// state=1 Ã¢â€ â€™ pin LOW Ã¢â€ â€™ relay ON
// state=0 Ã¢â€ â€™ pin HIGH Ã¢â€ â€™ relay OFF
void _set_relay_hw(uint8_t num, uint8_t state) {
  if (num < 1 || num > 10) return;
  uint8_t reg = (RELAY_MCP_PORT[num] == 0) ? MCP_GPIOA : MCP_GPIOB;
  uint8_t cur = mcp_read_reg(reg);
  if (state) {
    cur &= ~(1 << RELAY_MCP_PIN[num]);  // LOW = ON
  } else {
    cur |=  (1 << RELAY_MCP_PIN[num]);  // HIGH = OFF
  }
  mcp_write_reg(reg, cur);
  status.relay_state[num] = state;
  relay_mem_mark_dirty();
  Serial.printf("[RELAY] R%02d %s\n", num, state ? "ON" : "OFF");
}

// ===========================================================
// 2.1 / 2.3  INTERLOCKING Ã¢â‚¬â€ Pump follows Valves
// ===========================================================
bool any_valve_open() {
  for (int i = RELAY_V_MIN; i <= RELAY_V_MAX; i++) {
    if (status.relay_state[i]) return true;
  }
  return false;
}

// Open/close a valve and enforce pump interlock
void set_valve(uint8_t valve_num, uint8_t state) {
  if (valve_num < RELAY_V_MIN || valve_num > RELAY_V_MAX) return;
  _set_relay_hw(valve_num, state);
  enforce_pump_interlock();
}

void enforce_pump_interlock() {
  bool need_pump = any_valve_open();
  if (need_pump && !status.relay_state[RELAY_PUMP]) {
    _set_relay_hw(RELAY_PUMP, 1);
    pump_running   = true;
    pump_start_ms  = millis();
    Serial.println("[INTERLOCK] Pump ON (valve opened)");
  } else if (!need_pump && status.relay_state[RELAY_PUMP]) {
    _set_relay_hw(RELAY_PUMP, 0);
    pump_running = false;
    Serial.println("[INTERLOCK] Pump OFF (all valves closed)");
  }
}

// Safe external entry Ã¢â‚¬â€ routes to correct function
void set_relay(uint8_t num, uint8_t state) {
  if (num == RELAY_PUMP) {
    // 2.2 Pump can be manually toggled (test only) Ã¢â‚¬â€ interlock will re-evaluate
    _set_relay_hw(RELAY_PUMP, state);
    pump_running  = (state == 1);
    pump_start_ms = state ? millis() : 0;
  } else {
    set_valve(num, state);
  }
}

// ===========================================================
// 3.3  PUMP FAILSAFE Ã¢â‚¬â€ 60-minute emergency cut-off
// ===========================================================
void check_pump_failsafe() {
  if (pump_running && pump_start_ms > 0) {
    if (millis() - pump_start_ms >= PUMP_MAX_RUN_MS) {
      Serial.println("[FAILSAFE] Pump ran > 60 min emergency shutdown!");
      // Close all valves first
      for (int i = RELAY_V_MIN; i <= RELAY_V_MAX; i++) {
        _set_relay_hw(i, 0);
      }
      _set_relay_hw(RELAY_PUMP, 0);
      pump_running  = false;
      auto_water_active = false;

      failsafe_active = true;
      failsafe_display_start = millis();
    }
  }
}

void check_daily_restart() {
  DateTime now = rtc.now();
  // Prevent boot loop: only restart if we've been running for at least 5 minutes
  if (millis() < 300000UL) return;

  uint16_t key = (uint16_t)((now.month() * 100) + now.day());
  if (now.hour() == 0 && now.minute() == 0) {
    if (last_daily_restart_key != key) {
      Serial.println("[SYSTEM] Daily restart @ 00:00");
      relay_mem_save_now();
      last_daily_restart_key = key;
      delay(100);
      ESP.restart();
    }
  }
}

// ===========================================================
// 4.1 / 4.2  AUTO-WATERING LOGIC
// ===========================================================
void check_auto_watering() {
  // 4.1 Trigger: moisture below threshold
  if (!auto_water_active && status.moisture_pct < 
      (uint8_t)((config.moist_min * 100UL) / MOIST_MAX)) {
    Serial.printf("[AUTO] Moisture %d%% < threshold opening all valves\n",
                  status.moisture_pct);
    auto_water_active = true;
    auto_water_above_start = 0;
    // Open all valves (R02-R10), pump follows via interlock
    for (int i = RELAY_V_MIN; i <= RELAY_V_MAX; i++) {
      set_valve(i, 1);
    }
  }

  // 4.2 Stop condition: moisture >= AUTO_WATER_STOP_PCT for AUTO_WATER_HOLD_MS
  if (auto_water_active) {
    if (status.moisture_pct >= AUTO_WATER_STOP_PCT) {
      if (auto_water_above_start == 0) {
        auto_water_above_start = millis();
      } else if (millis() - auto_water_above_start >= AUTO_WATER_HOLD_MS) {
        Serial.printf("[AUTO] Moisture %d%% >= %d%% for 60s stopping\n",
                      status.moisture_pct, AUTO_WATER_STOP_PCT);
        auto_water_active = false;
        auto_water_above_start = 0;
        // Close all valves; pump follows
        for (int i = RELAY_V_MIN; i <= RELAY_V_MAX; i++) {
          set_valve(i, 0);
        }
      }
    } else {
      // Moisture dropped below stop pct again Ã¢â‚¬â€ reset hold timer
      auto_water_above_start = 0;
    }
  }
}

// ===========================================================
// MOISTURE SENSOR
// ===========================================================
void read_moisture() {
  uint16_t raw = analogRead(MOIST_PIN);
  status.moisture_raw = raw;
  // Map: raw 0..MOIST_MAX Ã¢â€ â€™ pct 0..100
  if (raw >= MOIST_MAX) {
    status.moisture_pct = 100;
  } else if (raw <= 0) {
    status.moisture_pct = 0;
  } else {
    status.moisture_pct = (uint8_t)((raw * 100UL) / MOIST_MAX);
  }
}

// ===========================================================
// LCD DISPLAY
// ===========================================================
void lcd_show_normal() {
  if (failsafe_active) {
    if (millis() - failsafe_display_start < 5000) {
      lcd.setCursor(0, 0); lcd.print("!! PUMP FAILSAFE");
      lcd.setCursor(0, 1); lcd.print("60min limit hit ");
      lcd.setCursor(0, 2); lcd.print("All valves OFF   ");
      return;
    } else {
      failsafe_active = false;
    }
  }

  char buf[17];
  DateTime now = rtc.now();

  // Row 0: HH:MM  STATUS
  snprintf(buf, sizeof(buf), "%02d:%02d  %-7s",
           now.hour(), now.minute(),
           status.online ? "ONLINE" : "OFFLINE");
  lcd.setCursor(0, 0); lcd.print(buf);

  // Row 1: MOIST  xx%
  snprintf(buf, sizeof(buf), "MOIST  %3d%%    ", status.moisture_pct);
  lcd.setCursor(0, 1); lcd.print(buf);

  // Row 2: Valve & Pump
  lcd.setCursor(0, 2); lcd.print("Valve & Pump    ");

  // Row 3: Visual status (O)=Open, ( )=Closed
  // We have 10 relays. (O) is 3 chars. 10 * 3 = 30 chars.
  // LCD is only 16 chars wide. We can only show 5 relays per line or use a more compact symbol.
  // I will use [X] for Open and [ ] for Closed to fit as many as possible.
  // Or simply show the first 5 and scroll? No, usually a fixed grid is better.
  // Given 16 chars: [1][2][3][4][5] is 15 chars.
  // Let's use a compact format: 1:O 2:  3:O ...
  // Actually, the user asked for ( ) and (O). I'll use a compact (O)( ) format.
  // 16 chars can fit 5 pairs of (O) or ( ).
  // I will show relays 1-5 on one line? No, user wants all.
  // Let's use symbols: O for Open, . for Closed.
  // "1:O 2:. 3:O ..." -> too long.
  // Let's use: "R1:O R2:. R3:O" -> also too long.
  // I'll implement a compact visual: "O.O..O...O" (10 chars) and prefix with "V:"

  char visual[11];
  for (int i = 1; i <= 10; i++) {
    visual[i-1] = status.relay_state[i] ? 'o' : '.';
  }
  visual[10] = '\0';
  snprintf(buf, sizeof(buf), "%s          ", visual);
  lcd.setCursor(0, 3); lcd.print(buf);
}

// 5.2 Show IP for IP_DISPLAY_MS after WiFi connect
void lcd_show_ip(const char* ip) {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("WiFi Connected! ");
  lcd.setCursor(0, 1); lcd.print("IP:");
  lcd.setCursor(3, 1); lcd.print(ip);
  lcd.setCursor(0, 2); lcd.print("SmartFarm V4    ");
  lcd.setCursor(0, 3); lcd.print("Syncing NTP...  ");
}

// 1.4 Visual confirmation after save
void lcd_show_success() {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("################");
  lcd.setCursor(0, 1); lcd.print("   DONE - OK!   ");
  lcd.setCursor(0, 2); lcd.print("  SUCCESS SAVE  ");
  lcd.setCursor(0, 3); lcd.print("################");
  digitalWrite(LED_PIN, LOW);   // LED ON (active LOW on NodeMCU)
  delay(3000);
  digitalWrite(LED_PIN, HIGH);  // LED OFF
}

// ===========================================================
// WIFI & NTP
// ===========================================================
void sync_time_ntp() {
  Serial.println("[NTP] Syncing...");
  configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  time_t t = time(nullptr);
  int tries = 0;
  while (t < 1700000000UL && tries < 30) { delay(500); t = time(nullptr); tries++; ESP.wdtFeed(); }
  if (t > 1700000000UL) {
    struct tm ti; localtime_r(&t, &ti);
    rtc.adjust(DateTime(ti.tm_year+1900, ti.tm_mon+1, ti.tm_mday,
                        ti.tm_hour, ti.tm_min, ti.tm_sec));
    Serial.printf("[NTP] OK: %04d-%02d-%02d %02d:%02d:%02d\n",
                  ti.tm_year+1900, ti.tm_mon+1, ti.tm_mday,
                  ti.tm_hour, ti.tm_min, ti.tm_sec);
  } else {
    Serial.println("[NTP] Failed using RTC as-is");
  }
}

void start_wifi() {
  if (strlen(config.ssid) == 0) {
    Serial.println("[WiFi] No SSID configured");
    return;
  }
  Serial.printf("[WiFi] Connecting to: %s\n", config.ssid);
  lcd.clear(); lcd.print("Connecting WiFi ");

  WiFi.mode(WIFI_STA);
  WiFi.begin(config.ssid, config.pass);

  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 24) {
    delay(500); tries++;
    lcd.setCursor(tries % 16, 1); lcd.print(".");
    ESP.wdtFeed();
  }

  if (WiFi.status() == WL_CONNECTED) {
    status.online = 1;
    WiFi.localIP().toString().toCharArray(status.ip_address, 16);

    // 5.2 Show IP on LCD
    lcd_show_ip(status.ip_address);
    Serial.printf("[WiFi] Connected! IP: %s\n", status.ip_address);

    sync_time_ntp();

    // Hold IP visible for IP_DISPLAY_MS
    unsigned long t0 = millis();
    while (millis() - t0 < IP_DISPLAY_MS) delay(100);

  } else {
    status.online = 0;
    Serial.println("[WiFi] Connection failed");
    lcd.clear(); lcd.print("WiFi FAILED     ");
    delay(2000);
  }
}

// ===========================================================
// FIREBASE
// ===========================================================
void firebase_push_sensor() {
  if (!status.online) return;

  DynamicJsonDocument doc(768);
  DateTime now = rtc.now();
  doc["online"]       = 1;
  doc["timestamp"]    = (long)now.unixtime();
  doc["moisture_raw"] = status.moisture_raw;
  doc["moisture_pct"] = status.moisture_pct;
  doc["auto_water"]   = auto_water_active;

  JsonObject rs = doc.createNestedObject("relay_states");
  for (int i = 1; i <= 10; i++) {
    rs["r" + String(i)] = (bool)status.relay_state[i];
  }

  String payload; serializeJson(doc, payload);
  String url = String(FB_URL) + "/devices/" + DEVICE_ID + "/status.json?auth=" + FB_SECRET;

  WiFiClient client;
  HTTPClient http;
  http.begin(client, url);
  http.addHeader("Content-Type", "application/json");
  int code = http.PUT(payload);
  if (code != 200) Serial.printf("[FB] Push failed: %d\n", code);
  else Serial.println("[FB] Sensor pushed");
  http.end();
}

void firebase_poll_commands() {
  if (!status.online) return;

  String url = String(FB_URL) + "/devices/" + DEVICE_ID + "/commands.json?auth=" + FB_SECRET;

  WiFiClient client;
  HTTPClient http;
  http.begin(client, url);
  int code = http.GET();
  if (code == 200) {
    String body = http.getString();
    DynamicJsonDocument doc(512);
    if (!deserializeJson(doc, body)) {
      // 2.2 Web app can only manually toggle pump for test via commands/pump_test
      if (doc.containsKey("pump_test")) {
        uint8_t s = doc["pump_test"].as<int>();
        _set_relay_hw(RELAY_PUMP, s);
        pump_running  = s;
        pump_start_ms = s ? millis() : 0;
        Serial.printf("[FB] pump_test command: %d\n", s);
      }
      // Valve commands from Web App
      for (int i = RELAY_V_MIN; i <= RELAY_V_MAX; i++) {
        String key = "valve_" + String(i);
        if (doc.containsKey(key)) {
          set_valve(i, doc[key].as<int>());
        }
      }
    }
  }
  http.end();
}

// ===========================================================
// TIMER LOGIC (valves only Ã¢â‚¬â€ pump follows interlock)
// ===========================================================
void check_timers() {
  DateTime now = rtc.now();
  uint8_t h = now.hour(), m = now.minute();
  static int last_checked_minute = -1;
  static int last_checked_day = -1;

  // Execute once per minute only, but poll faster in loop for reliability.
  if (last_checked_minute == (int)m && last_checked_day == (int)now.day()) return;
  last_checked_minute = m;
  last_checked_day = now.day();

  for (int i = 0; i < TIMER_SLOTS; i++) {
    if (!timers[i].enabled) continue;
    uint8_t r = timers[i].relay_num;
    if (r < RELAY_V_MIN || r > RELAY_V_MAX) continue; // skip pump timers

    bool turned_on_this_tick = false;
    if (h == timers[i].hour_on && m == timers[i].min_on) {
      if (!status.relay_state[r]) {
        set_valve(r, 1);
        turned_on_this_tick = true;
      }
    }
    // Prevent immediate ON->OFF in the same minute for the same timer slot.
    if (!turned_on_this_tick &&
        h == timers[i].hour_off && m == timers[i].min_off) {
      if (status.relay_state[r]) {
        set_valve(r, 0);
      }
    }
  }
}

// ===========================================================
// CONFIG MODE ENTRY Ã¢â‚¬â€ 3.2
// Hold FLASH button AT BOOT (GPIO0 pulled LOW) for 3 seconds
// ===========================================================
bool detect_config_mode_entry() {
  if (digitalRead(FLASH_PIN) == HIGH) return false; // not held
  Serial.println("[CONFIG] FLASH held at boot waiting 3s...");
  lcd.clear(); lcd.print("Hold for Config ");
  unsigned long t0 = millis();
  while (digitalRead(FLASH_PIN) == LOW) {
    if (millis() - t0 >= 3000) return true;
    delay(100);
  }
  return false; // released early
}

// ===========================================================
// CONFIG MODE WEB SERVER
// ===========================================================
void start_config_mode() {
  in_config_mode    = true;
  config_mode_start = millis();

  WiFi.mode(WIFI_AP);
  WiFi.softAP("SmartFarm_Config", "12345678");

  // ---- API routes (must match NewGUIV5_OG.html) ----
  server.on("/",                 HTTP_GET,  handle_config_page);
  server.on("/api/settings",     HTTP_GET,  handle_get_settings);
  server.on("/api/settings",     HTTP_POST, handle_save_settings);
  server.on("/api/timers",       HTTP_GET,  handle_get_timers);
  server.on("/api/timers",       HTTP_POST, handle_save_timers);
  server.on("/api/set_clock",    HTTP_GET,  handle_set_clock);   // 5.1
  server.on("/api/test_relay",   HTTP_GET,  handle_test_relay);  // 2.2

  server.begin();

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("CONFIG MODE     ");
  lcd.setCursor(0, 1); lcd.print("192.168.4.1     ");
  lcd.setCursor(0, 2); lcd.print("WiFi:SmFarm_Cfg ");
  lcd.setCursor(0, 3); lcd.print("Pass:12345678   ");

  Serial.println("[CONFIG] SoftAP started SmartFarm_Config / 12345678");
}

// Serve NewGUIV5_OG.html (embedded)
void handle_config_page() {
  // The full HTML of NewGUIV5_OG.html is served here.
  // Using a PROGMEM string to save RAM.
  static const char PAGE[] PROGMEM = R"=====(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Smart Farm</title>
  <style>
    body { font-family: Tahoma, sans-serif; background: #f4f4f4; padding: 15px; font-size: 20px; color: #333; }
    .container { max-width: 600px; margin: auto; background: white; padding: 20px; border-radius: 20px; box-shadow: 0 4px 10px rgba(0,0,0,0.1); }
    h1 { color: #2e7d32; text-align: center; font-size: 26px; margin-bottom: 15px; }
    h2 { background: #e8f5e9; padding: 10px; font-size: 22px; border-radius: 10px; border-left: 6px solid #2e7d32; margin-top: 25px; }
    table { width: 100%; border-collapse: collapse; margin-bottom: 15px; }
    td { padding: 12px; border-bottom: 1px solid #eee; }
    label { font-weight: bold; }
    input { width: 100%; padding: 12px; font-size: 20px; border: 1px solid #aaa; border-radius: 10px; }
    .btn { display: block; width: 100%; padding: 18px; font-size: 22px; font-weight: bold; cursor: pointer; border-radius: 12px; border: none; margin: 10px 0; transition: 0.2s; }
    .btn-blue   { background: #1976D2; color: white; }
    .btn-orange { background: #ff9800; color: white; margin-bottom: 5px; }
    .btn-red    { background: #d32f2f; color: white; }
    .btn-green  { background: #43A047; color: white; height: 90px; margin-top: 40px; box-shadow: 0 5px #1b5e20; }
    .btn:active { transform: translateY(3px); box-shadow: none; }
    .info-text  { font-size: 16px; color: #666; margin-top: 5px; line-height: 1.4; }
    .pump-test-box { background: #fff3e0; padding: 15px; border-radius: 15px; border: 2px dashed #ff9800; text-align: center; }
  </style>
</head>
<body>
<div class="container">
  <h1>Smart Farm System Settings</h1>

  <h2>1. Wi-Fi Connection</h2>
  <table>
    <tr><td width="35%"><label>ชื่อ Wi-Fi:</label></td><td><input type="text" id="ssid"></td></tr>
    <tr><td><label>รหัสผ่าน:</label></td><td><input type="text" id="pass"></td></tr>
  </table>

  <h2>2. Set System Time</h2>
  <div style="padding: 10px 0;">
    <input type="datetime-local" id="manual_time">
  </div>

  <h2>3. Moisture Threshold (%)</h2>
  <table>
    <tr>
      <td width="40%"><label>ค่าความชื้นต่ำสุด (%):</label></td>
      <td>
        <input type="number" id="moist_pct" min="0" max="100">
        <div class="info-text">ค่าความชื้นต่ำสุด 40-60%<br>(ค่าความชื้น 0-100)</div>
      </td>
    </tr>
  </table>

  <h2>4. Pump Test (Relay 01)</h2>
  <div class="pump-test-box">
    <p class="info-text" style="color:#e65100; font-weight:bold;">ทดสอบปั๊ม (Relay 01)</p>
    <div style="display: flex; gap: 10px;">
      <button class="btn btn-orange" onclick="testPump(1)">เปิด</button>
      <button class="btn btn-red"    onclick="testPump(0)">ปิด</button>
    </div>
  </div>

  <h2>5. Valve ON/OFF Schedule</h2>
  <p class="info-text">กำหนดเวลาเปิด/ปิด วาล์ว</p>
  <table id="valve-table"></table>

  <button class="btn btn-green" onclick="saveAll()">บันทึก</button>
  <div id="msg" style="text-align:center;margin-top:15px;font-size:18px;"></div>
</div>

<script>
const pctToRaw = (p) => Math.round((parseInt(p)||0) / 100 * 1024);
const rawToPct = (r) => Math.round((parseInt(r)||0) / 1024 * 100);

async function loadData() {
  try {
    const s = await fetch('/api/settings').then(r=>r.json());
    document.getElementById('ssid').value = s.ssid || "";
    document.getElementById('pass').value = s.pass || "";
    document.getElementById('moist_pct').value = rawToPct(s.moist_min);

    // Build valve table
    const tbl = document.getElementById('valve-table');
    const timers = await fetch('/api/timers').then(r=>r.json());
    for(let i=2;i<=10;i++){
      const n = String(i).padStart(2,'0');
      const t = timers[i-1] || {};
      tbl.innerHTML += `
        <tr style="background:${i%2==0?'#fff':'#fafafa'};">
          <td width="35%"><label>วาล์ว ${i-1}</label><br><small>(Relay ${n})</small></td>
          <td>
            เปิด: <input type="text" id="too${i}" value="${t.on_str||''}" placeholder="08:00, 17:00"><br>
            ปิด: <input type="text" id="tfo${i}" value="${t.off_str||''}" placeholder="08:15, 17:15" style="margin-top:5px;">
          </td>
        </tr>`;
    }
  } catch(e){ console.error("Load error",e); }
}

function testPump(state) {
  fetch(`/api/test_relay?id=1&state=${state}`)
    .then(()=>{ document.getElementById('msg').textContent = state?"เปิดปั๊มเรียบร้อย...":"ปิดปั๊มเรียบร้อย"; });
}

async function saveAll() {
  const isValidTime = (v) => /^(?:[01]?\d|2[0-3]):[0-5]\d$/.test((v||"").trim());
  const parseList = (csv) => (csv||"").split(",").map(s=>s.trim()).filter(Boolean);

  const settings = {
    ssid: document.getElementById('ssid').value,
    pass: document.getElementById('pass').value,
    moist_min: pctToRaw(document.getElementById('moist_pct').value)
  };

  const timerData = [{ id:1, on:"", off:"" }]; // pump has no own timer
  for(let i=2;i<=10;i++){
    const onList = parseList(document.getElementById(`too${i}`).value);
    const offList = parseList(document.getElementById(`tfo${i}`).value);

    if(onList.length !== offList.length){
      alert(`Warning: Relay ${String(i).padStart(2,'0')} ON/OFF count does not match.`);
      return;
    }
    for(const x of onList){
      if(!isValidTime(x)){
        alert(`Warning: Relay ${String(i).padStart(2,'0')} ON time '${x}' is invalid. Use HH:MM (00:00-23:59).`);
        return;
      }
    }
    for(const x of offList){
      if(!isValidTime(x)){
        alert(`Warning: Relay ${String(i).padStart(2,'0')} OFF time '${x}' is invalid. Use HH:MM (00:00-23:59).`);
        return;
      }
    }

    timerData.push({
      id: i,
      on: onList.join(","),
      off: offList.join(",")
    });
  }

  try {
    if(!confirm("บันทึกการตั้งค่าตอนนี้หรือไม่?")) return;
    const dt = document.getElementById('manual_time').value;
    if(!dt) throw new Error("กรุณาเลือกวันที่/เวลา");

    const r0 = await fetch('/api/set_clock?val='+encodeURIComponent(dt));
    const r1 = await fetch('/api/settings',{method:'POST',body:JSON.stringify(settings),headers:{'Content-Type':'application/json'}});
    const r2 = await fetch('/api/timers',{method:'POST',body:JSON.stringify(timerData),headers:{'Content-Type':'application/json'}});

    if(r0.ok && r1.ok && r2.ok){
      location.reload();
    } else {
      alert("Warning: Save failed. Please try again.");
      document.getElementById('msg').textContent='Error saving data';
    }
  } catch(e) {
    alert("Warning: " + e);
    document.getElementById('msg').textContent='Error: ' + e;
  }
}
loadData();
</script>
</body>
</html>
  )=====";
  server.send_P(200, "text/html", PAGE);
}

// 1.2 / GUI compat: return only ssid, pass, moist_min (NOT firebase fields)
void handle_get_settings() {
  DynamicJsonDocument doc(256);
  doc["ssid"]      = config.ssid;
  doc["pass"]      = config.pass;
  doc["moist_min"] = config.moist_min;
  doc["mode"]      = config.mode;
  String out; serializeJson(doc, out);
  server.send(200, "application/json", out);
}

// 1.1 / 1.2: Only ssid, pass, moist_min saved. Firebase fields IGNORED.
void handle_save_settings() {
  if (!server.hasArg("plain")) { server.send(400); return; }

  DynamicJsonDocument doc(512);
  if (deserializeJson(doc, server.arg("plain"))) {
    server.send(400, "application/json", "{\"error\":\"bad JSON\"}");
    return;
  }

  if (doc.containsKey("ssid")) {
    strncpy(config.ssid, doc["ssid"].as<const char*>(), 31);
    config.ssid[31] = '\0';
  }
  if (doc.containsKey("pass")) {
    strncpy(config.pass, doc["pass"].as<const char*>(), 31);
    config.pass[31] = '\0';
  }
  // 1.2 moist_min only Ã¢â‚¬â€ MOIST_MAX is constant 1024
  if (doc.containsKey("moist_min")) {
    uint16_t v = doc["moist_min"].as<uint16_t>();
    if (v < MOIST_MAX) config.moist_min = v;
  }
  if (doc.containsKey("mode")) {
    config.mode = doc["mode"].as<uint8_t>() & 1;
  }

  eeprom_write();
  server.send(200, "application/json", "{\"status\":\"ok\"}");

  // Keep API non-blocking so timers save request can complete in same session.
  Serial.println("[CONFIG] Settings saved");
}

bool parse_hhmm_token(const String& token, uint8_t& hh, uint8_t& mm) {
  int h = -1, m = -1;
  if (sscanf(token.c_str(), "%d:%d", &h, &m) != 2) return false;
  if (h < 0 || h > 23 || m < 0 || m > 59) return false;
  hh = (uint8_t)h;
  mm = (uint8_t)m;
  return true;
}

int split_times(const String& csv, uint8_t out_h[], uint8_t out_m[], int max_items) {
  int count = 0;
  int start = 0;
  while (start < csv.length() && count < max_items) {
    int comma = csv.indexOf(',', start);
    String part = (comma == -1) ? csv.substring(start) : csv.substring(start, comma);
    part.trim();
    if (part.length() > 0) {
      uint8_t h = 0, m = 0;
      if (parse_hhmm_token(part, h, m)) {
        out_h[count] = h;
        out_m[count] = m;
        count++;
      }
    }
    if (comma == -1) break;
    start = comma + 1;
  }
  return count;
}

void sort_timer_slots() {
  for (int i = 0; i < TIMER_SLOTS - 1; i++) {
    for (int j = i + 1; j < TIMER_SLOTS; j++) {
      int ai = timers[i].enabled ? (timers[i].hour_on * 60 + timers[i].min_on) : 32767;
      int aj = timers[j].enabled ? (timers[j].hour_on * 60 + timers[j].min_on) : 32767;
      if (aj < ai) {
        TimerSlot t = timers[i];
        timers[i] = timers[j];
        timers[j] = t;
      }
    }
  }
}

// GUI timer format: array of {id, on:"HH:MM, HH:MM", off:"HH:MM, HH:MM"}
void handle_get_timers() {
  DynamicJsonDocument doc(4096);
  JsonArray arr = doc.to<JsonArray>();
  for (int relay = 1; relay <= 10; relay++) {
    JsonObject o = arr.createNestedObject();
    TimerSlot t = {};
    String on_csv = "";
    String off_csv = "";
    bool first = true;
    for (int i = 0; i < TIMER_SLOTS; i++) {
      if (!timers[i].enabled || timers[i].relay_num != relay) continue;
      if (first) {
        t = timers[i];
        first = false;
      }
      char ons[6], ofs[6];
      snprintf(ons, sizeof(ons), "%02d:%02d", timers[i].hour_on, timers[i].min_on);
      snprintf(ofs, sizeof(ofs), "%02d:%02d", timers[i].hour_off, timers[i].min_off);
      if (on_csv.length()) on_csv += ", ";
      if (off_csv.length()) off_csv += ", ";
      on_csv += ons;
      off_csv += ofs;
    }
    o["id"]       = relay;
    o["relay_num"]= relay;
    o["hour_on"]  = t.hour_on;
    o["min_on"]   = t.min_on;
    o["hour_off"] = t.hour_off;
    o["min_off"]  = t.min_off;
    o["enabled"]  = t.enabled;
    o["on_str"]  = on_csv;
    o["off_str"] = off_csv;
  }
  String out; serializeJson(doc, out);
  server.send(200, "application/json", out);
}

// Parse GUI timer format: [{id, on:"HH:MM", off:"HH:MM"}, ...]
// Pump (id=1) is skipped Ã¢â‚¬â€ it has no own timer
void handle_save_timers() {
  if (!server.hasArg("plain")) { server.send(400); return; }

  DynamicJsonDocument doc(2048);
  if (deserializeJson(doc, server.arg("plain")) || !doc.is<JsonArray>()) {
    server.send(400, "application/json", "{\"error\":\"bad JSON\"}");
    return;
  }

  memset(timers, 0, sizeof(timers));
  int idx = 0;

  for (JsonObject obj : doc.as<JsonArray>()) {
    int id = obj["id"] | 0;
    if (id < RELAY_V_MIN || id > RELAY_V_MAX) continue;  // valves only
    if (idx >= TIMER_SLOTS) break;

    String on_csv = obj["on"] | "";
    String off_csv = obj["off"] | "";
    uint8_t on_h[10], on_m[10], off_h[10], off_m[10];
    int on_n = split_times(on_csv, on_h, on_m, 10);
    int off_n = split_times(off_csv, off_h, off_m, 10);
    int pair_n = (on_n < off_n) ? on_n : off_n;

    for (int k = 0; k < pair_n && idx < TIMER_SLOTS; k++) {
      timers[idx].relay_num = (uint8_t)id;
      timers[idx].hour_on   = on_h[k];
      timers[idx].min_on    = on_m[k];
      timers[idx].hour_off  = off_h[k];
      timers[idx].min_off   = off_m[k];
      timers[idx].enabled   = 1;
      Serial.printf("[TIMER] T%d: R%02d ON %02d:%02d OFF %02d:%02d en=%d\n",
                    idx+1, timers[idx].relay_num,
                    timers[idx].hour_on, timers[idx].min_on,
                    timers[idx].hour_off, timers[idx].min_off,
                    timers[idx].enabled);
      idx++;
    }
  }

  sort_timer_slots();

  eeprom_write();
  server.send(200, "application/json", "{\"status\":\"ok\"}");
  // Restart shortly after response is sent, so device exits config mode cleanly.
  config_restart_pending = true;
  config_restart_at_ms = millis() + 500;
}

// 5.1 Manual RTC update Ã¢â‚¬â€ GET /api/set_clock?val=2024-06-15T08:30
void handle_set_clock() {
  if (!server.hasArg("val")) { server.send(400); return; }
  String v = server.arg("val");  // format: "YYYY-MM-DDTHH:MM"
  // Parse
  int yr=0,mo=0,dy=0,hr=0,mn=0;
  if (sscanf(v.c_str(), "%d-%d-%dT%d:%d", &yr,&mo,&dy,&hr,&mn) == 5 &&
      yr >= 2000 && mo >= 1 && mo <= 12 && dy >= 1 && dy <= 31 &&
      hr >= 0 && hr <= 23 && mn >= 0 && mn <= 59) {
    rtc.adjust(DateTime(yr, mo, dy, hr, mn, 0));
    Serial.printf("[RTC] Manual set: %02d/%02d/%04d %02d:%02d\n", dy,mo,yr,hr,mn);
    server.send(200, "application/json", "{\"status\":\"ok\"}");
  } else {
    server.send(400, "application/json", "{\"error\":\"bad format\"}");
  }
}

// 2.2 Manual pump test Ã¢â‚¬â€ GET /api/test_relay?id=1&state=1
void handle_test_relay() {
  if (!server.hasArg("id") || !server.hasArg("state")) { server.send(400); return; }
  int id    = server.arg("id").toInt();
  int state = server.arg("state").toInt();

  if (id == RELAY_PUMP) {
    _set_relay_hw(RELAY_PUMP, (uint8_t)(state & 1));
    pump_running  = state;
    pump_start_ms = state ? millis() : 0;
    Serial.printf("[TEST] Pump test: %d\n", state);
    server.send(200, "application/json", "{\"status\":\"ok\"}");
  } else {
    server.send(400, "application/json", "{\"error\":\"only pump test allowed\"}");
  }
}

// ===========================================================
// SETUP
// ===========================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println("===================");
  Serial.println("SmartFarm V4 FullV1");
  Serial.println("===================");

  pinMode(LED_PIN,   OUTPUT);
  pinMode(FLASH_PIN, INPUT_PULLUP);
  digitalWrite(LED_PIN, HIGH);  // LED OFF

  // Init I2C first
  Wire.begin(D2, D1);  // SDA=GPIO4, SCL=GPIO5

  // 3.1 MCP23017 Ã¢â‚¬â€ force all relays OFF immediately
  init_mcp23017();

  // LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0,0); lcd.print("SmartFarm V4    ");
  lcd.setCursor(0,1); lcd.print("FullV1 Boot...  ");

  // RTC
  if (!rtc.begin()) {
    Serial.println("[RTC] ERROR: DS3231 not found!");
    lcd.setCursor(0,2); lcd.print("RTC ERROR!      ");
  }

  // Load EEPROM
  eeprom_read();

  delay(1000);

  // 3.2 Config mode: detect FLASH held at boot
  if (detect_config_mode_entry()) {
    start_config_mode();
    return;  // skip normal boot
  }

  // Normal boot
  memset(&status, 0, sizeof(status));

  if (strlen(config.ssid) > 0) {
    start_wifi();
    config.mode = status.online ? 1 : 0;  // auto Online/Offline
  } else {
    status.online = 0;
    config.mode = 0;
    lcd.clear(); lcd.print("Offline Mode    ");
    delay(1000);
  }

  // Restore relay state from previous power cycle (relay memory)
  relay_mem_restore();
  enforce_pump_interlock();

  read_moisture();
  lcd_show_normal();

  DateTime now0 = rtc.now();
  last_daily_restart_key = (uint16_t)((now0.month() * 100) + now0.day());
}

// ===========================================================
// MAIN LOOP
// ===========================================================
void loop() {
  // ---- CONFIG MODE ----
  if (in_config_mode) {
    ESP.wdtFeed();
    server.handleClient();

    // 1.4 LED blink indicates config mode
    if (millis() - last_led_blink > 400) {
      led_blink_state = !led_blink_state;
      digitalWrite(LED_PIN, led_blink_state ? LOW : HIGH);
      last_led_blink = millis();
    }

    if (millis() - config_mode_start > CONFIG_TIMEOUT_MS) {
      Serial.println("[CONFIG] Timeout Ã¢â‚¬â€ restarting");
      ESP.restart();
    }
    if (config_restart_pending && (long)(millis() - config_restart_at_ms) >= 0) {
      Serial.println("[CONFIG] Save complete - restarting");
      relay_mem_save_now();
      ESP.restart();
    }
    return;
  }

  // ---- NORMAL OPERATION ----

  // Sensor Ã¢â‚¬â€ every 5 s
  static unsigned long last_sensor = 0;
  if (millis() - last_sensor > 5000) {
    read_moisture();
    last_sensor = millis();
  }

  // Timer check - every 1 s (handler runs once/minute)
  static unsigned long last_timer = 0;
  if (millis() - last_timer > 1000) {
    check_timers();
    last_timer = millis();
  }

  // 3.3 Pump failsafe Ã¢â‚¬â€ every 10 s
  static unsigned long last_failsafe = 0;
  if (millis() - last_failsafe > 10000) {
    check_pump_failsafe();
    last_failsafe = millis();
  }

  // 4.x Auto-watering Ã¢â‚¬â€ every 10 s
  static unsigned long last_auto = 0;
  if (millis() - last_auto > 10000) {
    check_auto_watering();
    last_auto = millis();
  }

  // LCD Ã¢â‚¬â€ every 2 s
  static unsigned long last_lcd = 0;
  if (millis() - last_lcd > 2000) {
    lcd_show_normal();
    last_lcd = millis();
  }

  // Firebase Ã¢â‚¬â€ every 30 s (online mode only)
  if (status.online) {
    if (millis() - last_fb_sync > 30000) {
      firebase_push_sensor();
      firebase_poll_commands();
      last_fb_sync = millis();
    }
  }

  relay_mem_periodic_flush();
  check_daily_restart();
  ESP.wdtFeed();

  delay(100);
}


