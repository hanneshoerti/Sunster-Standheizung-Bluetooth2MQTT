/*
 * Sunster Standheizung  ->  Bluetooth (BLE)  ->  ESP32  ->  WLAN / MQTT / Web-Dashboard
 * ======================================================================================
 * Hardware:  AZDelivery ESP32 D1 Mini NodeMCU (ESP32-WROOM-32), jeder ESP32 mit BLE geht
 *
 * Arduino IDE:
 *   ESP32-Core:       3.x (getestet 3.1.1)
 *   Board:            "ESP32 Dev Module" (oder "WEMOS D1 MINI ESP32")
 *   Partition Scheme: "Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)"
 *   Bibliotheken:     NimBLE-Arduino 2.x (h2zero), PubSubClient (Nick O'Leary)
 *
 * Optional: secrets.example.h nach secrets.h kopieren (Fallback-WLANs, Heizungs-MAC).
 *
 * Erster Start: ESP oeffnet das WLAN "Dieselheizung" (kein Passwort),
 *               dort http://192.168.4.1/config aufrufen und alles eintragen.
 *
 * MQTT (Praefix = "Dieselheizung", aenderbar) – siehe README.md fuer die volle Liste:
 *   Lesen:     status (0 Aus, 1 Zuendung, 2 Einschalten, 3 Heizbetrieb, 4 Ausschalten),
 *              status_text, power, leistung, spannung, ausblastemp, raumtemp, laufzeit,
 *              betriebsstunden, starts, timer_rest, laufzeit_timer, heizzeiten,
 *              naechste_heizzeit, ble, ble_rssi, online, system/...
 *   Schreiben: set/power, set/level, set/refresh, set/laufzeit_timer, set/timer_plus,
 *              set/heizzeiten, set/ble
 *
 * Protokoll (aus eigenem Mitschnitt der App):
 *   Service FFE0 / Characteristic FFE1, Notification-basiert.
 *   Antwort: Byte 0x05 Status, 0x09 Stufe, 0x0B Spannung*10,
 *            0x0D Ausblastemperatur (0..255), 0x0F Raumtemperatur (int8)
 *
 * Changelog:
 *   2.1.0  Verbrauch und Heizleistung (Schaetzung aus der Leistungsstufe):
 *          - Heizleistung in kW und Dieselverbrauch in l/h, live im Dashboard
 *          - Diesel und Waerme heute/gesamt (Tageswechsel um Mitternacht)
 *          - Tankueberwachung mit Fuellstand, Restlaufzeit und Warnung
 *          - Tanken mit Kalibrierung (Korrekturfaktor aus nachgetankter Menge)
 *          - Neue Seite "Verbrauch" mit Tabelle je Stufe und Einstellungen
 *          - Neue MQTT-Topics (heizleistung, verbrauch, diesel_*, waerme_*, tank_*)
 *   2.0.0  Grosser Umbau nach Vorbild MXR4000GT-Gateway:
 *          - Neues Live-Dashboard (Gauges, Kacheln, Schalter, Stufenwahl)
 *          - Heizzeiten: 8 Wochenprogramme (Tage, Startzeit, Dauer, Stufe)
 *          - Laufzeit-Timer mit "+30 min", Laufzeit/Betriebsstunden/Starts
 *          - OTA-Update mit Fortschrittsbalken und automatischem Neuladen
 *          - Diagnose-Seite: Rohdaten der letzten Antwort + Ereignisprotokoll
 *          - Dauerbetrieb: Hardware-Watchdog, Heap-Waechter, BLE-Neuverbindung bei
 *            Funkstille, Neustart wenn Heizung 2 h nicht erreichbar
 *          - "BLE trennen" fuer die Handy-App (automatisch zurueck nach 30 min)
 *          - Fallback-WLANs ueber secrets.h, NTP-Zeit (Europa/Wien)
 *          - Optional Home-Assistant-Discovery
 *          - Neue MQTT-Topics, bestehende Topics unveraendert
 *   1.0.1  FIX: Raumtemperatur bei Minusgraden (vorzeichenbehaftetes Byte),
 *          Ausblastemperatur bleibt vorzeichenlos 0..255 Grad
 *   1.0.0  Erste Version: BLE, MQTT (ioBroker), Web-Dashboard, Config mit
 *          WLAN-Suche, OTA, Status-Klartext, Schalten per MQTT
 */

#define FW_VERSION "2.1.0"

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <time.h>
#include "esp_task_wdt.h"

// ============================================================
//  Optionale Zugangsdaten (secrets.h, steht in .gitignore)
// ============================================================
#if __has_include("secrets.h")
  #include "secrets.h"
#endif
#ifndef FIXED_SSID
  #define FIXED_SSID   ""
  #define FIXED_PASS   ""
#endif
#ifndef FIXED_SSID2
  #define FIXED_SSID2  ""
  #define FIXED_PASS2  ""
#endif
#ifndef DEFAULT_HEATER_MAC
  #define DEFAULT_HEATER_MAC ""
#endif

// ============================================================
//  Konfiguration / Defaults
// ============================================================
#define AP_SSID                   "Dieselheizung"
#define DEFAULT_HOSTNAME          "Dieselheizung"
#define DEFAULT_MQTT_PORT         1883
#define DEFAULT_MQTT_TOPIC        "Dieselheizung"
#define DEFAULT_POLL_INTERVAL     10     // s, Statusabfrage per BLE
#define DEFAULT_PUBLISH_INTERVAL  60     // s, Heartbeat fuer MQTT
#define DATA_STALE_MS             35000  // so lange gilt ein Status als gueltig

#define TZ_INFO             "CET-1CEST,M3.5.0,M10.5.0/3"   // Europa/Wien
#define NTP_SERVER          "pool.ntp.org"

// Dauerbetrieb
#define WDT_TIMEOUT_S        90                 // Hardware-Watchdog
#define BLE_LOST_REBOOT_MS   (2UL * 3600000UL)  // Neustart, wenn Heizung so lange nicht erreichbar
#define BLE_OFF_MAX_MS       (30UL * 60000UL)   // "BLE trennen" endet automatisch
#define BLE_SILENT_MS        60000              // keine Antwort -> neu verbinden
#define HEAP_MIN_BYTES       25000              // darunter Neustart
#define STATS_SAVE_MS        (10UL * 60000UL)   // Betriebsstunden alle 10 min sichern

#define SLOT_N               8                  // Anzahl Heizzeiten

// Verbrauchsschaetzung
#define DIESEL_KWH_L         9.9f               // Heizwert Diesel (kWh pro Liter)
#define DEF_FUEL_MIN         0.16f              // l/h bei Stufe 1 (Typenschild)
#define DEF_FUEL_MAX         0.62f              // l/h bei Stufe 10 (Typenschild)
#define DEF_EFFICIENCY       85                 // Wirkungsgrad in %

struct Config {
  char ssid[64];
  char wifi_pass[64];
  char mqtt_host[64];
  uint16_t mqtt_port;
  char mqtt_user[32];
  char mqtt_pass[64];
  char hostname[32];
  char mqtt_topic[32];
  char heater_mac[24];
  uint16_t poll_interval;
  uint16_t publish_interval;
  bool     ble_autostart;   // BLE nach dem Start aktiv
  bool     ha_discovery;    // Home-Assistant-Discovery senden
  uint16_t max_run_min;     // Laufzeit-Timer (0 = aus)
  bool     sched_enabled;   // Heizzeiten aktiv
  float    fuel_min;        // l/h bei Stufe 1
  float    fuel_max;        // l/h bei Stufe 10
  uint8_t  efficiency;      // Wirkungsgrad %
  float    tank_cap;        // Tankinhalt in l (0 = keine Tankueberwachung)
  uint8_t  tank_warn;       // Warnung unter x %
};

struct Slot {               // eine Heizzeit
  uint8_t  en;              // aktiv
  uint8_t  days;            // Bit 0 = Mo ... Bit 6 = So
  uint8_t  hh, mm;          // Startzeit
  uint16_t dur;             // Dauer in min
  uint8_t  lvl;             // Leistungsstufe (0 = unveraendert)
  uint8_t  rsv;
};

struct HeaterState {
  uint8_t status;
  uint8_t level;
  float   voltage;
  int     exhaust;
  int     room;
};

// ============================================================
//  Befehle (aus den Python-Skripten)
// ============================================================
static const uint8_t CMD_BASE[16] = {
  0x02,0x41,0x00,0x0f,0x00,0x0b,0x00,0x04,0x00,0x12,0x0d,0x00,0xaa,0x55,0x0c,0x22
};
static void build_cmd(uint8_t* out, uint8_t b16, uint8_t b17, uint8_t chk) {
  memcpy(out, CMD_BASE, 16);
  out[16] = b16; out[17] = b17; out[18] = 0x00; out[19] = chk;
}
static void cmd_status(uint8_t* o) { build_cmd(o, 0x01, 0x00, 0x2f); }
static void cmd_on(uint8_t* o)     { build_cmd(o, 0x03, 0x01, 0x32); }
static void cmd_off(uint8_t* o)    { build_cmd(o, 0x03, 0x00, 0x31); }
static void cmd_level(uint8_t* o, uint8_t lvl) { build_cmd(o, 0x04, lvl, 0x32 + lvl); }

// ============================================================
//  Globale Variablen
// ============================================================
Config       cfg;
Preferences  prefs;
Slot         slots[SLOT_N];
HeaterState  hs;
portMUX_TYPE hs_mux = portMUX_INITIALIZER_UNLOCKED;

WiFiClient   wifi_client;
PubSubClient mqtt(wifi_client);
WebServer    web_server(80);

// BLE
NimBLEClient*               ble_client = nullptr;
NimBLERemoteCharacteristic* ble_char   = nullptr;
volatile bool     ble_enabled     = true;   // false = fuer Handy-App getrennt
volatile bool     ble_connected   = false;
volatile bool     ble_connecting  = false;
volatile bool     ota_running     = false;
volatile int      ble_rssi        = 0;
volatile uint32_t ble_hold_until  = 0;      // BLE pausieren (WLAN-Suche)
volatile uint32_t last_rx_ms      = 0;
volatile bool     have_data       = false;
uint32_t          ble_connect_count = 0;
uint32_t          ble_fail_count    = 0;
uint32_t          ble_off_since     = 0;
char              ble_state_txt[32] = "Start";

// letzte Rohantwort (Diagnose)
uint8_t           last_frame[32];
uint8_t           last_frame_len = 0;
uint32_t          frame_count    = 0;

// Befehle an die Heizung (werden im BLE-Task gesendet)
volatile int8_t   pending_power   = -1;     // -1 nichts, 0 aus, 1 ein
volatile int8_t   pending_level   = -1;     // -1 nichts, 0..10
volatile bool     pending_refresh = false;
volatile uint32_t pending_cmd_ms  = 0;

// WLAN / MQTT
bool     ap_mode           = false;
uint32_t last_reconnect_ms = 0;
uint32_t mqtt_sub_ms       = 0;
uint32_t mirror_ms         = 0;
bool     ha_done           = false;

// Laufzeit / Statistik
bool     run_on          = false;  // Heizung laeuft (Status 1..3)
uint32_t run_start_ms    = 0;
uint32_t run_secs        = 0;      // Sekunden des aktuellen Laufs
uint16_t run_extend_min  = 0;      // "+30 min"
int32_t  timer_left_min  = -1;     // Restzeit Laufzeit-Timer (-1 = inaktiv)
uint32_t stat_run_s      = 0;      // Betriebszeit gesamt (s)
uint32_t stat_starts     = 0;      // Anzahl Starts
bool     stats_dirty     = false;

// Verbrauch / Tank (Schaetzung)
double   fuel_total_l    = 0;      // Diesel gesamt
double   fuel_today_l    = 0;      // Diesel heute
double   heat_total_kwh  = 0;      // Waerme gesamt
double   heat_today_kwh  = 0;      // Waerme heute
int32_t  today_key       = -1;     // Jahr*1000+Tag des Jahres fuer "heute"
float    tank_l          = -1;     // Tankinhalt (-1 = unbekannt)
float    since_full_l    = -1;     // berechneter Verbrauch seit "voll getankt" (-1 = unbekannt)
float    last_cal_factor = 0;      // zuletzt ermittelter Korrekturfaktor
bool     tank_warned     = false;

// Heizzeiten
int8_t   sched_idx       = -1;     // laufende Heizzeit (-1 = keine)
uint32_t sched_end_ms    = 0;
bool     sched_started   = false;  // diese Heizzeit hat die Heizung eingeschaltet
uint8_t  sched_tries     = 0;
uint32_t sched_try_ms    = 0;
uint8_t  stop_tries      = 0;      // Wiederholungen fuer Ausschalten am Ende
uint32_t stop_try_ms     = 0;

static const uint16_t TIMER_OPTS[] = { 0, 30, 60, 90, 120, 180, 240, 360, 480 };
static const char* DAY_SHORT[7] = { "Mo", "Di", "Mi", "Do", "Fr", "Sa", "So" };

// ============================================================
//  Hilfsfunktionen
// ============================================================
String html_esc(const char* s) {
  String o;
  for (; *s; s++) {
    switch (*s) {
      case '&':  o += "&amp;";  break;
      case '<':  o += "&lt;";   break;
      case '>':  o += "&gt;";   break;
      case '\'': o += "&#39;";  break;
      case '"':  o += "&quot;"; break;
      default:   o += *s;
    }
  }
  return o;
}

String json_esc(const char* s) {
  String o;
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') { o += '\\'; o += *s; }
    else if ((uint8_t)*s < 0x20) o += ' ';
    else o += *s;
  }
  return o;
}

void hs_snapshot(HeaterState& out) {
  taskENTER_CRITICAL(&hs_mux);
  out = hs;
  taskEXIT_CRITICAL(&hs_mux);
}

bool data_valid() { return have_data && (millis() - last_rx_ms) < DATA_STALE_MS; }

const char* status_text(uint8_t s) {
  switch (s) {
    case 0:  return "Aus";
    case 1:  return "Zündung";
    case 2:  return "Einschalten";
    case 3:  return "Heizbetrieb";
    case 4:  return "Ausschalten";
    default: return "Unbekannt";
  }
}
bool status_is_on(uint8_t s) { return s >= 1 && s <= 3; }
bool power_is_on() { HeaterState h; hs_snapshot(h); return status_is_on(h.status); }

bool mac_valid() { return strlen(cfg.heater_mac) == 17; }
bool time_ok()   { return time(nullptr) > 1700000000; }

String timer_label(uint16_t m) {
  if (m == 0) return "Aus";
  if (m < 60) return String(m) + " min";
  if (m % 60) return String(m / 60) + ",5 h";
  return String(m / 60) + " h";
}
bool timer_valid(int m) {
  for (uint16_t o : TIMER_OPTS) if (o == m) return true;
  return false;
}

String hm(uint8_t h, uint8_t m) {
  char b[6];
  snprintf(b, sizeof(b), "%02u:%02u", h, m);
  return String(b);
}

const char* reset_reason_txt() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "Stromversorgung ein";
    case ESP_RST_SW:       return "Software-Neustart";
    case ESP_RST_PANIC:    return "Absturz";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "Watchdog";
    case ESP_RST_BROWNOUT: return "Unterspannung (Netzteil prüfen)";
    case ESP_RST_EXT:      return "Reset-Taste";
    default:               return "Unbekannt";
  }
}

// ============================================================
//  Ereignisprotokoll (Ringpuffer)
// ============================================================
#define EVLOG_N   40
#define EVLOG_LEN 96
char     evlog[EVLOG_N][EVLOG_LEN];
uint8_t  evlog_head  = 0;
uint8_t  evlog_count = 0;
portMUX_TYPE evlog_mux = portMUX_INITIALIZER_UNLOCKED;

void log_event(const char* fmt, ...) {
  char msg[72];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(msg, sizeof(msg), fmt, ap);
  va_end(ap);
  char ts[24];
  time_t now = time(nullptr);
  if (now > 1700000000) {
    struct tm lt;
    localtime_r(&now, &lt);
    strftime(ts, sizeof(ts), "%d.%m. %H:%M:%S", &lt);
  } else {
    snprintf(ts, sizeof(ts), "+%lus", (unsigned long)(millis() / 1000));
  }
  char line[EVLOG_LEN];
  snprintf(line, sizeof(line), "%s  %s", ts, msg);
  Serial.printf("[EVT] %s\n", line);
  taskENTER_CRITICAL(&evlog_mux);
  strlcpy(evlog[evlog_head], line, EVLOG_LEN);
  evlog_head = (evlog_head + 1) % EVLOG_N;
  if (evlog_count < EVLOG_N) evlog_count++;
  taskEXIT_CRITICAL(&evlog_mux);
}

// ============================================================
//  Konfiguration laden / speichern  (Schluessel kompatibel zu 1.x)
// ============================================================
void slots_defaults() {
  for (int i = 0; i < SLOT_N; i++) {
    slots[i] = { 0, 0x1F, 6, 0, 60, 0, 0 };    // Mo-Fr 06:00, 60 min, aus
  }
}

void config_load() {
  memset(&cfg, 0, sizeof(cfg));
  strlcpy(cfg.hostname,   DEFAULT_HOSTNAME,   sizeof(cfg.hostname));
  strlcpy(cfg.mqtt_topic, DEFAULT_MQTT_TOPIC, sizeof(cfg.mqtt_topic));
  strlcpy(cfg.heater_mac, DEFAULT_HEATER_MAC, sizeof(cfg.heater_mac));

  prefs.begin("heizung", true);
  prefs.getString("ssid",  cfg.ssid,       sizeof(cfg.ssid));
  prefs.getString("wpass", cfg.wifi_pass,  sizeof(cfg.wifi_pass));
  prefs.getString("mhost", cfg.mqtt_host,  sizeof(cfg.mqtt_host));
  cfg.mqtt_port = prefs.getUShort("mport", DEFAULT_MQTT_PORT);
  prefs.getString("muser", cfg.mqtt_user,  sizeof(cfg.mqtt_user));
  prefs.getString("mpass", cfg.mqtt_pass,  sizeof(cfg.mqtt_pass));
  if (prefs.isKey("host"))  prefs.getString("host",  cfg.hostname,   sizeof(cfg.hostname));
  if (prefs.isKey("topic")) prefs.getString("topic", cfg.mqtt_topic, sizeof(cfg.mqtt_topic));
  if (prefs.isKey("mac"))   prefs.getString("mac",   cfg.heater_mac, sizeof(cfg.heater_mac));
  cfg.poll_interval    = prefs.getUShort("poll", DEFAULT_POLL_INTERVAL);
  cfg.publish_interval = prefs.getUShort("pub",  DEFAULT_PUBLISH_INTERVAL);
  cfg.ble_autostart    = prefs.getBool("bleauto", true);
  cfg.ha_discovery     = prefs.getBool("ha", false);
  cfg.max_run_min      = prefs.getUShort("maxrun", 0);
  cfg.sched_enabled    = prefs.getBool("schedon", true);
  slots_defaults();
  if (prefs.getBytesLength("slots") == sizeof(slots)) prefs.getBytes("slots", slots, sizeof(slots));
  stat_run_s  = prefs.getULong("st_run", 0);
  stat_starts = prefs.getULong("st_cnt", 0);
  cfg.fuel_min   = prefs.getFloat("fmin", DEF_FUEL_MIN);
  cfg.fuel_max   = prefs.getFloat("fmax", DEF_FUEL_MAX);
  cfg.efficiency = prefs.getUChar("eff", DEF_EFFICIENCY);
  cfg.tank_cap   = prefs.getFloat("tcap", 0);
  cfg.tank_warn  = prefs.getUChar("twarn", 15);
  fuel_total_l   = prefs.getDouble("f_tot", 0);
  fuel_today_l   = prefs.getDouble("f_day", 0);
  heat_total_kwh = prefs.getDouble("h_tot", 0);
  heat_today_kwh = prefs.getDouble("h_day", 0);
  today_key      = prefs.getInt("daykey", -1);
  tank_l         = prefs.getFloat("tank", -1);
  since_full_l   = prefs.getFloat("sfull", -1);
  last_cal_factor= prefs.getFloat("calf", 0);
  prefs.end();

  if (!(cfg.fuel_min > 0.01f && cfg.fuel_min < 5)) cfg.fuel_min = DEF_FUEL_MIN;
  if (!(cfg.fuel_max >= cfg.fuel_min && cfg.fuel_max < 5)) cfg.fuel_max = max(DEF_FUEL_MAX, cfg.fuel_min);
  if (cfg.efficiency < 50 || cfg.efficiency > 100) cfg.efficiency = DEF_EFFICIENCY;
  if (!(cfg.tank_cap >= 0 && cfg.tank_cap <= 500)) cfg.tank_cap = 0;
  if (cfg.tank_warn > 90) cfg.tank_warn = 15;
  if (cfg.tank_cap <= 0) tank_l = -1;
  else if (tank_l > cfg.tank_cap) tank_l = cfg.tank_cap;

  if (strcmp(cfg.hostname, "Heizung_Gateway") == 0)        // alter Standard aus 1.0.0
    strlcpy(cfg.hostname, DEFAULT_HOSTNAME, sizeof(cfg.hostname));
  if (cfg.poll_interval < 3)    cfg.poll_interval = 3;
  if (cfg.publish_interval < 5) cfg.publish_interval = 5;
  if (!timer_valid(cfg.max_run_min)) cfg.max_run_min = 0;
  for (int i = 0; i < SLOT_N; i++) {                         // Werte absichern
    if (slots[i].hh > 23) slots[i].hh = 0;
    if (slots[i].mm > 59) slots[i].mm = 0;
    if (slots[i].lvl > 10) slots[i].lvl = 0;
    slots[i].days &= 0x7F;
  }
}

void config_save() {
  prefs.begin("heizung", false);
  prefs.putString("ssid",  cfg.ssid);
  prefs.putString("wpass", cfg.wifi_pass);
  prefs.putString("mhost", cfg.mqtt_host);
  prefs.putUShort("mport", cfg.mqtt_port);
  prefs.putString("muser", cfg.mqtt_user);
  prefs.putString("mpass", cfg.mqtt_pass);
  prefs.putString("host",  cfg.hostname);
  prefs.putString("topic", cfg.mqtt_topic);
  prefs.putString("mac",   cfg.heater_mac);
  prefs.putUShort("poll",  cfg.poll_interval);
  prefs.putUShort("pub",   cfg.publish_interval);
  prefs.putBool("bleauto", cfg.ble_autostart);
  prefs.putBool("ha",      cfg.ha_discovery);
  prefs.putUShort("maxrun",cfg.max_run_min);
  prefs.putBool("schedon", cfg.sched_enabled);
  prefs.end();
}

void slots_save() {
  prefs.begin("heizung", false);
  prefs.putBytes("slots", slots, sizeof(slots));
  prefs.putBool("schedon", cfg.sched_enabled);
  prefs.end();
}

void stats_save() {
  prefs.begin("heizung", false);
  prefs.putULong("st_run", stat_run_s);
  prefs.putULong("st_cnt", stat_starts);
  prefs.putDouble("f_tot", fuel_total_l);
  prefs.putDouble("f_day", fuel_today_l);
  prefs.putDouble("h_tot", heat_total_kwh);
  prefs.putDouble("h_day", heat_today_kwh);
  prefs.putInt("daykey", today_key);
  prefs.putFloat("tank", tank_l);
  prefs.putFloat("sfull", since_full_l);
  prefs.putFloat("calf", last_cal_factor);
  prefs.end();
  stats_dirty = false;
}

void fuel_cfg_save() {
  prefs.begin("heizung", false);
  prefs.putFloat("fmin", cfg.fuel_min);
  prefs.putFloat("fmax", cfg.fuel_max);
  prefs.putUChar("eff", cfg.efficiency);
  prefs.putFloat("tcap", cfg.tank_cap);
  prefs.putUChar("twarn", cfg.tank_warn);
  prefs.end();
}

// ============================================================
//  Verbrauch / Heizleistung (Schaetzung aus der Leistungsstufe)
// ============================================================
float fuel_lph(int lvl) {                       // l/h bei Stufe 1..10, linear
  lvl = constrain(lvl, 1, 10);
  return cfg.fuel_min + (cfg.fuel_max - cfg.fuel_min) * (lvl - 1) / 9.0f;
}
float heat_kw(float lph) { return lph * DIESEL_KWH_L * cfg.efficiency / 100.0f; }

// aktueller Verbrauch: Heizbetrieb = eingestellte Stufe, Zuendung/Startphase = Stufe 1
float cur_lph() {
  if (!data_valid()) return 0;
  HeaterState h;
  taskENTER_CRITICAL(&hs_mux);
  h = hs;
  taskEXIT_CRITICAL(&hs_mux);
  if (h.status == 3) return fuel_lph(h.level);
  if (h.status == 1 || h.status == 2) return fuel_lph(1);
  return 0;
}

bool  tank_enabled() { return cfg.tank_cap > 0; }
bool  tank_known()   { return tank_enabled() && tank_l >= 0; }
float tank_pct()     { return tank_known() ? tank_l * 100.0f / cfg.tank_cap : -1; }

// Restlaufzeit in h bei aktuellem Verbrauch (aus: bei eingestellter Stufe)
float tank_hours() {
  if (!tank_known()) return -1;
  float r = cur_lph();
  if (r <= 0) {
    HeaterState h;
    taskENTER_CRITICAL(&hs_mux);
    h = hs;
    taskEXIT_CRITICAL(&hs_mux);
    r = fuel_lph(h.level ? h.level : 5);
  }
  return r > 0 ? tank_l / r : -1;
}

// ============================================================
//  Befehle (zentral fuer Web, MQTT, Heizzeiten, Timer)
// ============================================================
void sched_cancel(const char* why);

bool heater_power(bool on, const char* src) {
  if (data_valid() && on == power_is_on()) return true;    // schon so
  if (!on && sched_idx >= 0 && strcmp(src, "Heizzeit") != 0) sched_cancel("manuell ausgeschaltet");
  log_event("%s: Heizung %s", src, on ? "EIN" : "AUS");
  pending_cmd_ms = millis();
  pending_power  = on ? 1 : 0;
  return ble_connected;
}

bool heater_level(int l, const char* src, bool force = false) {
  if (l < 0 || l > 10) return false;
  if (!force && data_valid()) {
    HeaterState h; hs_snapshot(h);
    if (h.level == l) return true;
  }
  log_event("%s: Leistungsstufe %d", src, l);
  pending_cmd_ms = millis();
  pending_level  = l;
  return ble_connected;
}

bool set_max_run(int m, const char* src) {
  if (!timer_valid(m)) return false;
  if (cfg.max_run_min == m) return true;
  cfg.max_run_min = m;
  prefs.begin("heizung", false);
  prefs.putUShort("maxrun", m);
  prefs.end();
  log_event("%s: Laufzeit-Timer %s", src, timer_label(m).c_str());
  return true;
}

bool timer_extend(uint16_t m, const char* src) {
  if (timer_left_min < 0) return false;
  run_extend_min += m;
  log_event("%s: Timer +%u min", src, m);
  return true;
}

void set_sched_enabled(bool on, const char* src) {
  if (cfg.sched_enabled == on) return;
  cfg.sched_enabled = on;
  if (!on && sched_idx >= 0) sched_cancel("Heizzeiten deaktiviert");
  prefs.begin("heizung", false);
  prefs.putBool("schedon", on);
  prefs.end();
  log_event("%s: Heizzeiten %s", src, on ? "aktiviert" : "deaktiviert");
}

void set_ble_enabled(bool on, const char* src) {
  if (ble_enabled == on) return;
  ble_enabled = on;
  log_event("%s: BLE %s", src, on ? "verbunden" : "getrennt (Handy-App)");
}

// Tanken. added = nachgetankte Liter (0 = unbekannt), full = bis voll getankt,
// calibrate = Korrekturfaktor auf die Verbrauchswerte anwenden. Liefert eine Meldung.
String tank_refill(float added, bool full, bool calibrate, const char* src) {
  if (!tank_enabled()) return "Tanküberwachung ist nicht eingerichtet";
  String msg;
  if (full) {
    // Kalibrierung: nachgetankte Menge im Verhaeltnis zum berechneten Verbrauch seit dem letzten Volltanken
    if (added > 0 && since_full_l >= 0.5f) {
      last_cal_factor = added / since_full_l;
      msg = "Berechnet seit dem letzten Volltanken: " + String(since_full_l, 2) + " l, nachgetankt: " +
            String(added, 2) + " l, Faktor " + String(last_cal_factor, 2) + ". ";
      if (calibrate) {
        if (last_cal_factor >= 0.5f && last_cal_factor <= 2.0f) {
          cfg.fuel_min *= last_cal_factor;
          cfg.fuel_max *= last_cal_factor;
          fuel_cfg_save();
          msg += "Verbrauchswerte korrigiert.";
          log_event("%s: Kalibrierung Faktor %.2f", src, last_cal_factor);
        } else {
          msg += "Faktor unplausibel (erlaubt 0,5–2,0), nicht übernommen.";
        }
      }
    } else if (added > 0) {
      msg = "Für eine Kalibrierung zuerst einmal voll tanken und mindestens 0,5 l verbrauchen. ";
    }
    tank_l = cfg.tank_cap;
    since_full_l = 0;
    msg += "Tank auf voll gesetzt.";
    log_event("%s: Tank voll (%.1f l)", src, cfg.tank_cap);
  } else {
    if (added <= 0) return "Bitte die nachgetankte Menge angeben";
    tank_l = constrain((tank_l < 0 ? 0 : tank_l) + added, 0.0f, cfg.tank_cap);
    msg = "Tank um " + String(added, 1) + " l aufgefüllt.";
    log_event("%s: %.1f l nachgetankt", src, added);
  }
  tank_warned = false;
  stats_save();
  return msg;
}

bool tank_set(float liters, const char* src) {
  if (!tank_enabled() || liters < 0) return false;
  tank_l = min(liters, cfg.tank_cap);
  tank_warned = false;
  stats_save();
  log_event("%s: Tankstand %.1f l gesetzt", src, tank_l);
  return true;
}

// ============================================================
//  BLE
// ============================================================
static bool ble_write(const uint8_t* data, size_t len) {
  if (!ble_client || !ble_client->isConnected() || !ble_char) return false;
  bool resp = ble_char->canWrite();   // sonst Write-without-response
  return ble_char->writeValue(data, len, resp);
}

static void notify_cb(NimBLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
  taskENTER_CRITICAL(&hs_mux);
  last_frame_len = min(len, sizeof(last_frame));
  memcpy(last_frame, d, last_frame_len);
  frame_count++;
  if (len >= 0x10) {
    hs.status  = d[0x05];
    hs.level   = d[0x09];
    hs.voltage = d[0x0B] / 10.0f;
    hs.exhaust = d[0x0D];             // Ausblastemperatur: vorzeichenlos 0..255
    hs.room    = (int8_t)d[0x0F];     // Raumtemperatur: vorzeichenbehaftet (255 = -1)
  }
  taskEXIT_CRITICAL(&hs_mux);
  if (len < 0x10) return;
  last_rx_ms = millis();
  have_data  = true;
}

class ClientCB : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient*, int reason) override {
    log_event("BLE getrennt (Grund 0x%X)", reason);
  }
};
ClientCB client_cb;

static bool ble_connect() {
  ble_char = nullptr;
  strlcpy(ble_state_txt, "Verbinde...", sizeof(ble_state_txt));
  Serial.printf("[BLE] Verbinde mit %s ...\n", cfg.heater_mac);
  bool ok = ble_client->connect(NimBLEAddress(std::string(cfg.heater_mac), BLE_ADDR_PUBLIC));
  if (!ok) ok = ble_client->connect(NimBLEAddress(std::string(cfg.heater_mac), BLE_ADDR_RANDOM));
  if (!ok) {
    strlcpy(ble_state_txt, "Nicht erreichbar", sizeof(ble_state_txt));
    return false;
  }
  NimBLERemoteService* svc = ble_client->getService(NimBLEUUID((uint16_t)0xFFE0));
  if (svc) ble_char = svc->getCharacteristic(NimBLEUUID((uint16_t)0xFFE1));
  if (!ble_char) {
    strlcpy(ble_state_txt, "Service FFE0/FFE1 fehlt", sizeof(ble_state_txt));
    ble_client->disconnect();
    return false;
  }
  if (ble_char->canNotify() && !ble_char->subscribe(true, notify_cb)) {
    strlcpy(ble_state_txt, "Subscribe fehlgeschlagen", sizeof(ble_state_txt));
    ble_client->disconnect();
    return false;
  }
  strlcpy(ble_state_txt, "Verbunden", sizeof(ble_state_txt));
  return true;
}

void ble_task(void*) {
  NimBLEDevice::init("");
  ble_client = NimBLEDevice::createClient();
  ble_client->setClientCallbacks(&client_cb, false);
  ble_client->setConnectTimeout(8000);
  esp_task_wdt_add(NULL);

  uint32_t last_try = 0, last_poll = 0, status_after_cmd = 0, connected_ms = 0, last_rssi_ms = 0;
  uint8_t  fails = 0;
  uint8_t  buf[20];

  for (;;) {
    esp_task_wdt_reset();

    // "BLE trennen" endet automatisch nach 30 min
    if (!ble_enabled) {
      if (!ble_off_since) ble_off_since = millis();
      if (millis() - ble_off_since > BLE_OFF_MAX_MS) {
        log_event("BLE nach 30 min automatisch wieder aktiv");
        ble_enabled = true;
      }
    } else {
      ble_off_since = 0;
    }

    bool want = ble_enabled && !ota_running && mac_valid() && millis() >= ble_hold_until;
    if (!want) {
      if (ble_client->isConnected()) ble_client->disconnect();
      ble_connected = false;
      ble_char = nullptr;
      const char* t = !mac_valid() ? "Keine MAC konfiguriert" : ota_running ? "Pausiert (Update)" :
                      !ble_enabled ? "Getrennt (Handy-App)" : "Pausiert (WLAN-Suche)";
      strlcpy(ble_state_txt, t, sizeof(ble_state_txt));
      vTaskDelay(300 / portTICK_PERIOD_MS);
      continue;
    }

    if (!ble_client->isConnected()) {
      if (ble_connected) {
        ble_connected = false;
        ble_char = nullptr;
        strlcpy(ble_state_txt, "Getrennt", sizeof(ble_state_txt));
      }
      uint32_t backoff = min(5000UL * (fails + 1), 60000UL);
      if (last_try == 0 || millis() - last_try >= backoff) {
        last_try = millis();
        ble_connecting = true;
        bool ok = ble_connect();
        ble_connecting = false;
        if (ok) {
          ble_connected = true;
          ble_connect_count++;
          fails = 0;
          connected_ms = millis();
          last_rx_ms = millis();
          last_poll = 0;
          log_event("BLE verbunden mit %s", cfg.heater_mac);
        } else {
          ble_fail_count++;
          if (fails < 11) fails++;
        }
      }
      vTaskDelay(300 / portTICK_PERIOD_MS);
      continue;
    }
    ble_connected = true;

    // Befehle, die laenger als 10 s warten, werden verworfen – eine Heizung
    // soll nicht Minuten spaeter ploetzlich schalten.
    bool fresh = (millis() - pending_cmd_ms) < 10000;
    int8_t pp = pending_power;
    if (pp >= 0) {
      pending_power = -1;
      if (!fresh) {
        log_event("Alter Schaltbefehl verworfen");
      } else {
        if (pp) cmd_on(buf); else cmd_off(buf);
        Serial.printf("[BLE] Sende %s\n", pp ? "EIN" : "AUS");
        ble_write(buf, 20);
        status_after_cmd = millis() + 1500;
        if (pending_level >= 0) vTaskDelay(700 / portTICK_PERIOD_MS);
      }
    }
    int8_t pl = pending_level;
    if (pl >= 0) {
      pending_level = -1;
      if (!fresh) {
        log_event("Alter Leistungsbefehl verworfen");
      } else {
        cmd_level(buf, (uint8_t)pl);
        Serial.printf("[BLE] Sende Leistungsstufe %d\n", pl);
        ble_write(buf, 20);
        status_after_cmd = millis() + 1500;
      }
    }

    // Statusabfrage
    bool due = last_poll == 0 || (millis() - last_poll >= (uint32_t)cfg.poll_interval * 1000UL);
    if (pending_refresh || due || (status_after_cmd && millis() >= status_after_cmd)) {
      pending_refresh  = false;
      status_after_cmd = 0;
      last_poll = millis();
      cmd_status(buf);
      if (!ble_write(buf, 20)) Serial.println("[BLE] Status-Write fehlgeschlagen");
    }

    // Funkstille -> neu verbinden
    if (millis() - connected_ms > BLE_SILENT_MS && millis() - last_rx_ms > BLE_SILENT_MS) {
      log_event("Keine Antwort seit 60 s – BLE neu verbinden");
      ble_client->disconnect();
    }

    if (millis() - last_rssi_ms > 10000) {
      last_rssi_ms = millis();
      ble_rssi = ble_client->getRssi();
    }
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

// ============================================================
//  Heizzeiten
// ============================================================
void sched_cancel(const char* why) {
  if (sched_idx < 0) return;
  log_event("Heizzeit %d beendet (%s)", sched_idx + 1, why);
  sched_idx = -1;
  sched_started = false;
}

// Minuten bis zum naechsten Start (oder -1); idx/day liefern Slot und Tagesoffset
int sched_next(int& idx, int& day_off) {
  idx = -1; day_off = 0;
  if (!time_ok()) return -1;
  time_t now = time(nullptr);
  struct tm lt;
  localtime_r(&now, &lt);
  int dow = (lt.tm_wday + 6) % 7;                // 0 = Mo
  int cur = lt.tm_hour * 60 + lt.tm_min;
  int best = -1;
  for (int i = 0; i < SLOT_N; i++) {
    const Slot& s = slots[i];
    if (!s.en || !s.days || !s.dur) continue;
    for (int d = 0; d < 8; d++) {
      if (!(s.days & (1 << ((dow + d) % 7)))) continue;
      int delta = d * 1440 + s.hh * 60 + s.mm - cur;
      if (delta <= 0) continue;
      if (best < 0 || delta < best) { best = delta; idx = i; day_off = d; }
      break;
    }
  }
  return best;
}

String sched_text() {
  if (!cfg.sched_enabled) return "Heizzeiten deaktiviert";
  if (!time_ok()) return "Uhrzeit nicht synchron";
  if (sched_idx >= 0) {
    time_t end = time(nullptr) + (int32_t)(sched_end_ms - millis()) / 1000;
    struct tm lt;
    localtime_r(&end, &lt);
    return "Läuft bis " + hm(lt.tm_hour, lt.tm_min) + " (Heizzeit " + String(sched_idx + 1) + ")";
  }
  int idx, d;
  if (sched_next(idx, d) < 0) return "Keine Heizzeit geplant";
  const Slot& s = slots[idx];
  time_t now = time(nullptr);
  struct tm lt;
  localtime_r(&now, &lt);
  String day = d == 0 ? "Heute" : d == 1 ? "Morgen" : String(DAY_SHORT[((lt.tm_wday + 6) % 7 + d) % 7]);
  String t = day + " " + hm(s.hh, s.mm) + " · " + String(s.dur) + " min";
  if (s.lvl) t += " · Stufe " + String(s.lvl);
  return t;
}

// einmal pro Minute: Starts pruefen
void sched_minute(const struct tm& lt) {
  if (!cfg.sched_enabled) return;
  int dow = (lt.tm_wday + 6) % 7;
  for (int i = 0; i < SLOT_N; i++) {
    const Slot& s = slots[i];
    if (!s.en || !s.dur || !(s.days & (1 << dow))) continue;
    if (s.hh != lt.tm_hour || s.mm != lt.tm_min) continue;
    bool was_on   = data_valid() && power_is_on();
    bool prev     = sched_idx >= 0 && sched_started;   // laeuft schon eine von uns gestartete Heizzeit?
    sched_idx     = i;
    sched_end_ms  = millis() + (uint32_t)s.dur * 60000UL;
    sched_started = prev || !was_on;
    stop_tries    = 0;
    sched_tries   = 1;
    sched_try_ms  = millis();
    log_event("Heizzeit %d: Start (%u min%s)", i + 1, s.dur, s.lvl ? ", mit Stufe" : "");
    if (!was_on) heater_power(true, "Heizzeit");
    if (s.lvl) heater_level(s.lvl, "Heizzeit", true);
  }
}

// laufend: Wiederholungen und Ende
void sched_loop() {
  if (sched_idx >= 0) {
    // Einschalten wiederholen, falls die Heizung nicht anlief (max. 3 Versuche, 60 s Abstand)
    if (sched_started && sched_tries < 3 && millis() - sched_try_ms > 60000 &&
        ble_connected && data_valid() && !power_is_on()) {
      sched_tries++;
      sched_try_ms = millis();
      log_event("Heizzeit %d: Einschalten wiederholen (%u)", sched_idx + 1, sched_tries);
      heater_power(true, "Heizzeit");
    }
    if ((int32_t)(millis() - sched_end_ms) >= 0) {
      bool off = sched_started;
      log_event("Heizzeit %d: Ende%s", sched_idx + 1, off ? " – AUS" : " (war schon an, bleibt an)");
      sched_idx = -1;
      sched_started = false;
      if (off) {
        heater_power(false, "Heizzeit");
        stop_tries  = 1;
        stop_try_ms = millis();
      }
    }
  }
  // Ausschalten am Ende wiederholen, falls nicht angekommen (max. 5 Versuche)
  if (stop_tries && stop_tries < 5 && millis() - stop_try_ms > 60000) {
    if (data_valid() && !power_is_on()) {
      stop_tries = 0;
    } else if (ble_connected) {
      stop_tries++;
      stop_try_ms = millis();
      log_event("Heizzeit-Ende: Ausschalten wiederholen (%u)", stop_tries);
      heater_power(false, "Heizzeit");
    }
  } else if (stop_tries >= 5) {
    stop_tries = 0;
  }
}

// ============================================================
//  Laufzeit, Statistik, Laufzeit-Timer (1x pro Sekunde)
// ============================================================
// Tageswechsel fuer "heute"-Zaehler
void day_check() {
  if (!time_ok()) return;
  time_t now = time(nullptr);
  struct tm lt;
  localtime_r(&now, &lt);
  int32_t key = (lt.tm_year + 1900) * 1000 + lt.tm_yday;
  if (key == today_key) return;
  if (today_key >= 0) log_event("Neuer Tag – gestern %.2f l Diesel, %.1f kWh", fuel_today_l, heat_today_kwh);
  today_key = key;
  fuel_today_l = 0;
  heat_today_kwh = 0;
  stats_dirty = true;
}

// Verbrauch je Sekunde aufsummieren, Tank abziehen, Warnung
void fuel_tick() {
  float lph = cur_lph();
  if (lph <= 0) return;
  double l = lph / 3600.0;
  double kwh = heat_kw(lph) / 3600.0;
  fuel_total_l   += l;
  fuel_today_l   += l;
  heat_total_kwh += kwh;
  heat_today_kwh += kwh;
  if (since_full_l >= 0) since_full_l += l;
  if (tank_known()) {
    tank_l = max(0.0f, (float)(tank_l - l));
    float p = tank_pct();
    if (!tank_warned && p < cfg.tank_warn) {
      tank_warned = true;
      log_event("Tank fast leer: %.1f l (%.0f %%)", tank_l, p);
    }
  }
  stats_dirty = true;
}

void run_tick() {
  day_check();
  if (!data_valid()) return;                       // ohne Daten nichts aendern
  fuel_tick();
  bool on = power_is_on();
  if (on && !run_on) {
    run_on = true;
    run_start_ms = millis();
    run_secs = 0;
    run_extend_min = 0;
    stat_starts++;
    stats_dirty = true;
    log_event("Heizung läuft");
  } else if (!on && run_on) {
    run_on = false;
    timer_left_min = -1;
    log_event("Heizung aus nach %lu min", (unsigned long)(run_secs / 60));
    stats_save();
  }
  if (run_on) {
    run_secs++;
    stat_run_s++;
    stats_dirty = true;
    if (cfg.max_run_min) {
      uint32_t limit = (uint32_t)(cfg.max_run_min + run_extend_min) * 60;
      timer_left_min = run_secs >= limit ? 0 : (int32_t)((limit - run_secs + 59) / 60);
      static uint32_t last_stop = 0;
      if (run_secs >= limit && (last_stop == 0 || millis() - last_stop > 60000)) {
        last_stop = millis();
        log_event("Laufzeit-Timer: %u min erreicht", (unsigned)(limit / 60));
        heater_power(false, "Laufzeit-Timer");
      }
    } else {
      timer_left_min = -1;
    }
  }
}

// ============================================================
//  MQTT
// ============================================================
String T(const char* suffix) { return String(cfg.mqtt_topic) + "/" + suffix; }

void mqtt_cb(char* topic, byte* payload, unsigned int len) {
  if (len == 0) return;                           // geloeschter retained-Wert
  String t = topic;
  String v;
  for (unsigned int i = 0; i < len && i < 24; i++) v += (char)payload[i];
  v.trim();
  String vl = v;
  vl.toLowerCase();
  Serial.printf("[MQTT] RX %s = %s\n", topic, v.c_str());

  int slash = t.lastIndexOf('/');
  String cmd = t.substring(slash + 1);
  if (cmd == "refresh") { pending_refresh = true; return; }
  if (cmd == "timer_plus") {
    if (millis() - mqtt_sub_ms < 5000) return;
    timer_extend(v.toInt() > 0 ? v.toInt() : 30, "MQTT");
    return;
  }
  // Tank-Befehle (Tasten, werden nicht gespiegelt)
  if (cmd == "tank_voll" || cmd == "getankt" || cmd == "tank_liter") {
    if (millis() - mqtt_sub_ms < 5000) return;
    String vv = v;
    vv.replace(",", ".");
    float f = vv.toFloat();
    if (cmd == "tank_voll")       tank_refill(0, true, false, "MQTT");   // Wert egal (Taste)
    else if (cmd == "getankt")    tank_refill(f, false, false, "MQTT");
    else if (vv.length())         tank_set(f, "MQTT");
    return;
  }

  // Schutz: Die set-Topics zeigen auch den Istwert (damit die Datenpunkte im ioBroker
  // existieren). Das Echo davon und alte Werte direkt nach dem Verbinden duerfen nie schalten.
  if (millis() - mqtt_sub_ms < 5000 || millis() - mirror_ms < 1500) return;

  bool on  = vl == "on"  || vl == "true"  || vl == "1" || vl == "ein";
  bool off = vl == "off" || vl == "false" || vl == "0" || vl == "aus";

  if (cmd == "power") {
    if (on || off) heater_power(on, "MQTT");
  } else if (cmd == "level") {
    int l = v.toInt();
    if (v.length() && l >= 0 && l <= 10) heater_level(l, "MQTT");
  } else if (cmd == "laufzeit_timer") {
    bool done = false;
    for (uint16_t o : TIMER_OPTS) if (timer_label(o) == v) { set_max_run(o, "MQTT"); done = true; }
    if (!done && v.length() && isDigit(v[0])) set_max_run(v.toInt(), "MQTT");
  } else if (cmd == "heizzeiten") {
    if (on || off) set_sched_enabled(on, "MQTT");
  } else if (cmd == "ble") {
    if (on || off) set_ble_enabled(on, "MQTT");
  }
}

void publish_ha_discovery() {
  String id = cfg.hostname;
  id.replace(" ", "_");
  String dev = "\"dev\":{\"ids\":[\"" + id + "\"],\"name\":\"" + json_esc(cfg.hostname) +
               "\",\"mdl\":\"Standheizung\",\"mf\":\"Sunster\",\"sw\":\"" FW_VERSION "\"}";
  String av  = "\"avty_t\":\"" + T("online") + "\",\"pl_avail\":\"true\",\"pl_not_avail\":\"false\"";
  auto pub = [&](const char* comp, const char* oid, const String& body) {
    String topic = "homeassistant/" + String(comp) + "/" + id + "/" + oid + "/config";
    String p = "{" + body + ",\"uniq_id\":\"" + id + "_" + oid + "\"," + av + "," + dev + "}";
    mqtt.publish(topic.c_str(), p.c_str(), true);
  };
  auto sensor = [&](const char* oid, const char* name, const char* unit, const char* dc, const char* icon) {
    String b = "\"name\":\"" + String(name) + "\",\"stat_t\":\"" + T(oid) + "\"";
    if (unit[0]) b += ",\"unit_of_meas\":\"" + String(unit) + "\"";
    if (dc[0])   b += ",\"dev_cla\":\"" + String(dc) + "\",\"stat_cla\":\"measurement\"";
    if (icon[0]) b += ",\"ic\":\"" + String(icon) + "\"";
    pub("sensor", oid, b);
  };
  sensor("raumtemp",          "Raumtemperatur",    "°C",  "temperature", "");
  sensor("ausblastemp",       "Ausblastemperatur", "°C",  "temperature", "");
  sensor("spannung",          "Spannung",          "V",   "voltage",     "");
  sensor("leistung",          "Leistungsstufe",    "",    "",            "mdi:fire");
  sensor("status_text",       "Status",            "",    "",            "mdi:radiator");
  sensor("laufzeit",          "Laufzeit aktuell",  "min", "",            "mdi:timer-outline");
  sensor("betriebsstunden",   "Betriebsstunden",   "h",   "",            "mdi:counter");
  sensor("timer_rest",        "Timer Restzeit",    "min", "",            "mdi:timer-sand");
  sensor("naechste_heizzeit", "Nächste Heizzeit",  "",    "",            "mdi:calendar-clock");
  sensor("ble_rssi",          "BLE Signal",        "dBm", "signal_strength", "");
  sensor("heizleistung",      "Heizleistung (geschätzt)", "kW", "power", "");
  sensor("verbrauch",         "Dieselverbrauch aktuell",  "L/h", "",     "mdi:fuel");
  sensor("diesel_heute",      "Diesel heute",       "L",   "",            "mdi:gas-station");
  sensor("waerme_heute",      "Wärme heute",        "kWh", "",            "mdi:fire");
  pub("sensor", "diesel_gesamt", "\"name\":\"Diesel gesamt\",\"stat_t\":\"" + T("diesel_gesamt") +
      "\",\"unit_of_meas\":\"L\",\"dev_cla\":\"volume\",\"stat_cla\":\"total_increasing\",\"ic\":\"mdi:gas-station\"");
  pub("sensor", "waerme_gesamt", "\"name\":\"Wärme gesamt\",\"stat_t\":\"" + T("waerme_gesamt") +
      "\",\"unit_of_meas\":\"kWh\",\"dev_cla\":\"energy\",\"stat_cla\":\"total_increasing\"");
  if (tank_enabled()) {
    sensor("tank_liter",        "Tankinhalt",      "L",   "",            "mdi:fuel");
    sensor("tank_prozent",      "Tankfüllstand",   "%",   "",            "mdi:gauge");
    sensor("tank_restlaufzeit", "Tank Restlaufzeit", "h", "",            "mdi:timer-sand");
    pub("binary_sensor", "tank_warnung", "\"name\":\"Tank fast leer\",\"stat_t\":\"" + T("tank_warnung") +
        "\",\"pl_on\":\"true\",\"pl_off\":\"false\",\"dev_cla\":\"problem\"");
    pub("button", "tank_voll", "\"name\":\"Tank voll getankt\",\"cmd_t\":\"" + T("set/tank_voll") +
        "\",\"pl_prs\":\"1\",\"ic\":\"mdi:gas-station\"");
  }
  pub("binary_sensor", "ble", "\"name\":\"BLE Verbindung\",\"stat_t\":\"" + T("ble") +
      "\",\"pl_on\":\"true\",\"pl_off\":\"false\",\"dev_cla\":\"connectivity\"");
  pub("switch", "power", "\"name\":\"Heizung\",\"stat_t\":\"" + T("power") + "\",\"cmd_t\":\"" +
      T("set/power") + "\",\"pl_on\":\"true\",\"pl_off\":\"false\",\"ic\":\"mdi:radiator\"");
  pub("switch", "heizzeiten", "\"name\":\"Heizzeiten\",\"stat_t\":\"" + T("heizzeiten") + "\",\"cmd_t\":\"" +
      T("set/heizzeiten") + "\",\"pl_on\":\"true\",\"pl_off\":\"false\",\"ic\":\"mdi:calendar-clock\"");
  pub("number", "level", "\"name\":\"Leistungsstufe setzen\",\"stat_t\":\"" + T("leistung") + "\",\"cmd_t\":\"" +
      T("set/level") + "\",\"min\":1,\"max\":10,\"step\":1,\"ic\":\"mdi:fire\"");
  String opts;
  for (uint16_t o : TIMER_OPTS) opts += (opts.length() ? ",\"" : "\"") + timer_label(o) + "\"";
  pub("select", "laufzeit_timer", "\"name\":\"Laufzeit-Timer\",\"stat_t\":\"" + T("laufzeit_timer_text") +
      "\",\"cmd_t\":\"" + T("set/laufzeit_timer") + "\",\"options\":[" + opts + "],\"ic\":\"mdi:timer-off\"");
  pub("button", "timer_plus", "\"name\":\"Timer +30 min\",\"cmd_t\":\"" + T("set/timer_plus") +
      "\",\"pl_prs\":\"30\",\"ic\":\"mdi:timer-plus\"");
  pub("button", "refresh", "\"name\":\"Status abfragen\",\"cmd_t\":\"" + T("set/refresh") +
      "\",\"pl_prs\":\"1\",\"ic\":\"mdi:refresh\"");
  log_event("Home-Assistant-Discovery gesendet");
}

bool mqtt_connect() {
  if (!cfg.mqtt_host[0]) return false;
  mqtt.setServer(cfg.mqtt_host, cfg.mqtt_port);
  mqtt.setBufferSize(1024);
  mqtt.setCallback(mqtt_cb);
  String lwt = T("online");
  bool ok = cfg.mqtt_user[0]
    ? mqtt.connect(cfg.hostname, cfg.mqtt_user, cfg.mqtt_pass, lwt.c_str(), 0, true, "false")
    : mqtt.connect(cfg.hostname, nullptr, nullptr, lwt.c_str(), 0, true, "false");
  if (ok) {
    mqtt.publish(lwt.c_str(), "true", true);
    // eventuell gespeicherte (retained) Befehle am Broker loeschen, dann abonnieren
    const char* sets[] = { "power", "level", "refresh", "laufzeit_timer", "timer_plus", "heizzeiten", "ble",
                           "tank_voll", "getankt", "tank_liter" };
    for (const char* c : sets) mqtt.publish((T("set/") + c).c_str(), "", true);
    mqtt.subscribe(T("set/#").c_str());
    mqtt_sub_ms = millis();
    ha_done = false;
    log_event("MQTT verbunden");
  } else {
    Serial.printf("[MQTT] Fehler: %d\n", mqtt.state());
  }
  return ok;
}

void publish_all() {
  char b[32];
  HeaterState h;
  hs_snapshot(h);
  bool valid = data_valid();
  mqtt.publish(T("ble").c_str(), ble_connected ? "true" : "false", true);
  if (valid) {
    snprintf(b, sizeof(b), "%u", h.status);    mqtt.publish(T("status").c_str(), b, true);
    mqtt.publish(T("status_text").c_str(), status_text(h.status), true);
    mqtt.publish(T("power").c_str(), status_is_on(h.status) ? "true" : "false", true);
    snprintf(b, sizeof(b), "%u", h.level);     mqtt.publish(T("leistung").c_str(), b, true);
    snprintf(b, sizeof(b), "%.1f", h.voltage); mqtt.publish(T("spannung").c_str(), b, true);
    snprintf(b, sizeof(b), "%d", h.exhaust);   mqtt.publish(T("ausblastemp").c_str(), b, true);
    snprintf(b, sizeof(b), "%d", h.room);      mqtt.publish(T("raumtemp").c_str(), b, true);
  }
  snprintf(b, sizeof(b), "%lu", (unsigned long)(run_on ? run_secs / 60 : 0));
  mqtt.publish(T("laufzeit").c_str(), b, true);
  snprintf(b, sizeof(b), "%.1f", stat_run_s / 3600.0f);
  mqtt.publish(T("betriebsstunden").c_str(), b, true);
  snprintf(b, sizeof(b), "%lu", (unsigned long)stat_starts);
  mqtt.publish(T("starts").c_str(), b, true);
  snprintf(b, sizeof(b), "%ld", (long)(timer_left_min >= 0 ? timer_left_min : 0));
  mqtt.publish(T("timer_rest").c_str(), b, true);
  snprintf(b, sizeof(b), "%u", cfg.max_run_min);
  mqtt.publish(T("laufzeit_timer").c_str(), b, true);
  mqtt.publish(T("laufzeit_timer_text").c_str(), timer_label(cfg.max_run_min).c_str(), true);
  mqtt.publish(T("heizzeiten").c_str(), cfg.sched_enabled ? "true" : "false", true);
  mqtt.publish(T("naechste_heizzeit").c_str(), sched_text().c_str(), true);
  mqtt.publish(T("ble_aktiv").c_str(), ble_enabled ? "true" : "false", true);

  // Verbrauch / Heizleistung (Schaetzung)
  float lph = cur_lph();
  snprintf(b, sizeof(b), "%.2f", heat_kw(lph));   mqtt.publish(T("heizleistung").c_str(), b, true);
  snprintf(b, sizeof(b), "%.3f", lph);            mqtt.publish(T("verbrauch").c_str(), b, true);
  snprintf(b, sizeof(b), "%.2f", fuel_today_l);   mqtt.publish(T("diesel_heute").c_str(), b, true);
  snprintf(b, sizeof(b), "%.2f", fuel_total_l);   mqtt.publish(T("diesel_gesamt").c_str(), b, true);
  snprintf(b, sizeof(b), "%.2f", heat_today_kwh); mqtt.publish(T("waerme_heute").c_str(), b, true);
  snprintf(b, sizeof(b), "%.1f", heat_total_kwh); mqtt.publish(T("waerme_gesamt").c_str(), b, true);
  if (tank_known()) {
    snprintf(b, sizeof(b), "%.1f", tank_l);       mqtt.publish(T("tank_liter").c_str(), b, true);
    snprintf(b, sizeof(b), "%.0f", tank_pct());   mqtt.publish(T("tank_prozent").c_str(), b, true);
    snprintf(b, sizeof(b), "%.1f", tank_hours()); mqtt.publish(T("tank_restlaufzeit").c_str(), b, true);
    mqtt.publish(T("tank_warnung").c_str(), tank_pct() < cfg.tank_warn ? "true" : "false", true);
  }
  if (ble_connected) {
    snprintf(b, sizeof(b), "%d", ble_rssi);
    mqtt.publish(T("ble_rssi").c_str(), b);
  }

  // Istwerte auf den set-Topics (nicht retained, siehe Echo-Schutz in mqtt_cb)
  if (valid) {
    mqtt.publish(T("set/power").c_str(), status_is_on(h.status) ? "true" : "false");
    snprintf(b, sizeof(b), "%u", h.level);
    mqtt.publish(T("set/level").c_str(), b);
  }
  snprintf(b, sizeof(b), "%u", cfg.max_run_min);
  mqtt.publish(T("set/laufzeit_timer").c_str(), b);
  mqtt.publish(T("set/heizzeiten").c_str(), cfg.sched_enabled ? "true" : "false");
  mqtt.publish(T("set/ble").c_str(), ble_enabled ? "true" : "false");
  mirror_ms = millis();

  snprintf(b, sizeof(b), "%lu", millis() / 1000);
  mqtt.publish(T("system/uptime").c_str(), b);
  mqtt.publish(T("system/ip").c_str(), WiFi.localIP().toString().c_str());
  snprintf(b, sizeof(b), "%d", WiFi.RSSI());
  mqtt.publish(T("system/rssi").c_str(), b);
  mqtt.publish(T("system/version").c_str(), FW_VERSION, true);
}

// ============================================================
//  WLAN-Suche (Cache, siehe 1.0.0)
// ============================================================
struct ScanEntry { char ssid[33]; int rssi; bool open; };
ScanEntry     scan_list[20];
int           scan_count      = 0;
volatile bool scan_running    = false;
uint32_t      scan_started_ms = 0;

void scan_store(int n) {
  scan_count = 0;
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (!s.length()) continue;
    int  rssi = WiFi.RSSI(i);
    bool open = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);
    int found = -1;
    for (int k = 0; k < scan_count; k++) if (s == scan_list[k].ssid) { found = k; break; }
    if (found >= 0) { if (rssi > scan_list[found].rssi) scan_list[found].rssi = rssi; continue; }
    if (scan_count >= 20) continue;
    strlcpy(scan_list[scan_count].ssid, s.c_str(), sizeof(scan_list[0].ssid));
    scan_list[scan_count].rssi = rssi;
    scan_list[scan_count].open = open;
    scan_count++;
  }
  for (int i = 0; i < scan_count - 1; i++)
    for (int j = 0; j < scan_count - 1 - i; j++)
      if (scan_list[j].rssi < scan_list[j + 1].rssi) {
        ScanEntry t = scan_list[j]; scan_list[j] = scan_list[j + 1]; scan_list[j + 1] = t;
      }
}

String scan_options_html() {
  String h = "<option value=''>-- ";
  h += scan_count ? String(scan_count) + " Netzwerke" : String("keine Liste – Neu suchen klicken");
  h += " --</option>";
  for (int i = 0; i < scan_count; i++) {
    String s = html_esc(scan_list[i].ssid);
    h += "<option value=\"" + s + "\">" + s + "  (" + String(scan_list[i].rssi) + " dBm" +
         (scan_list[i].open ? ", offen" : "") + ")</option>";
  }
  return h;
}

// ============================================================
//  WiFi
// ============================================================
void wifi_start_ap() {
  ap_mode = true;
  // Vor dem AP scannen: waehrend eines Scans bricht der AP sonst kurz weg
  WiFi.disconnect();
  WiFi.mode(WIFI_STA);
  delay(200);
  int n = WiFi.scanNetworks(false, true);
  if (n > 0) scan_store(n);
  WiFi.scanDelete();
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID);
  log_event("AP-Modus: WLAN '%s' (%d Netze gefunden)", AP_SSID, n);
}

bool wifi_try(const char* ssid, const char* pass, uint32_t timeout_ms) {
  if (!ssid || !ssid[0]) return false;
  WiFi.disconnect();
  delay(200);
  WiFi.setHostname(cfg.hostname);      // muss vor WiFi.mode/begin gesetzt werden
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, pass);
  Serial.printf("[WiFi] Verbinde mit '%s'", ssid);
  uint32_t t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < timeout_ms) {
    delay(500);
    esp_task_wdt_reset();
    Serial.print(".");
  }
  Serial.println();
  return WiFi.status() == WL_CONNECTED;
}

// Reihenfolge: WLAN aus Config -> FIXED_SSID -> FIXED_SSID2 (aus secrets.h)
bool wifi_try_all() {
  if (cfg.ssid[0] && wifi_try(cfg.ssid, cfg.wifi_pass, 15000)) return true;
  if (strcmp(cfg.ssid, FIXED_SSID)  && wifi_try(FIXED_SSID,  FIXED_PASS,  12000)) return true;
  if (strcmp(cfg.ssid, FIXED_SSID2) && wifi_try(FIXED_SSID2, FIXED_PASS2, 12000)) return true;
  return false;
}

void wifi_connected_setup() {
  ap_mode = false;
  MDNS.begin(cfg.hostname);
  log_event("WLAN verbunden: %s, IP %s", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());
}

void wifi_connect_sta() {
  if (wifi_try_all()) wifi_connected_setup();
  else wifi_start_ap();
}

// ============================================================
//  Web-Interface: Rahmen + CSS
// ============================================================
String WH(const char* title) {
  return String("<!DOCTYPE html><html lang='de'><head><meta charset='UTF-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>") + html_esc(cfg.hostname) + "</title><style>"
    "body{font-family:sans-serif;margin:0;background:#1a1a2e;color:#e0e0e0}"
    ".w{max-width:960px;margin:0 auto;padding:16px}"
    "h1{color:#0f9;margin:10px 0 14px}h2{color:#0cf;border-bottom:1px solid #444;padding-bottom:4px;margin-top:0}"
    "nav{background:#16213e;padding:10px 16px;display:flex;gap:6px 10px;flex-wrap:wrap;align-items:center}"
    "nav b{color:#0f9;padding:5px 10px 5px 0}"
    "nav a{color:#0cf;text-decoration:none;padding:5px 10px;border-radius:5px}"
    "nav a:hover,nav a.act{background:#0cf;color:#000}"
    "table{width:100%;border-collapse:collapse;margin:8px 0}"
    "td,th{padding:7px 11px;border:1px solid #333;text-align:left}"
    "th{background:#16213e;color:#0cf}tr:hover{background:#1e2a4a}"
    "input,select{background:#16213e;color:#e0e0e0;border:1px solid #444;"
    "padding:6px 10px;border-radius:4px;box-sizing:border-box;font-size:1em}"
    ".row input,.row select{width:100%}input[type=checkbox]{width:auto!important;transform:scale(1.3)}"
    "input[type=submit],button{background:#0cf;color:#000;border:none;"
    "padding:10px 18px;border-radius:5px;cursor:pointer;font-weight:bold;font-size:.95em}"
    "button.red{background:#f55;color:#fff}button.grn{background:#0f9}"
    "button:disabled{background:#333;color:#777;cursor:not-allowed}"
    "button.sm{padding:3px 10px;font-size:.8em;margin-left:6px;vertical-align:middle}"
    "button.ghost{background:#2a3558;color:#cde}"
    ".card{background:#16213e;border-radius:10px;padding:15px;margin:10px 0}"
    ".row{display:flex;gap:10px;align-items:center;margin:8px 0}"
    ".row label{min-width:200px;color:#aaa}"
    ".btns{display:flex;gap:10px;flex-wrap:wrap;margin:8px 0}"
    ".badge{display:inline-block;padding:2px 8px;border-radius:10px;font-size:.85em}"
    ".on{background:#0f9;color:#000}.off{background:#f55;color:#fff}"
    ".hdr{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin:-4px 0 8px}"
    ".pill{padding:6px 16px;border-radius:20px;font-weight:bold;background:#333;color:#ccc}"
    ".pill.sm{font-size:.8em;padding:4px 12px;font-weight:normal}"
    ".p-run{background:#0f9;color:#000}.p-stop{background:#3a4466;color:#e0e0e0}"
    ".p-warm{background:#f90;color:#000}.p-cool{background:#4af;color:#000}.p-off{background:#333;color:#999}"
    ".live{margin-left:auto;color:#888;font-size:.85em;display:flex;align-items:center;gap:6px}"
    ".live i{width:9px;height:9px;border-radius:50%;background:#555;display:inline-block}"
    ".live i.on{background:#0f9;box-shadow:0 0 8px #0f9}"
    ".gauges{display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:10px;transition:opacity .5s}"
    ".gauges .card{margin:0}.gc{text-align:center}.gc h3{margin:0 0 4px;color:#aaa;font-weight:normal;font-size:.95em}"
    ".gauge{width:100%;max-width:250px}"
    ".g-bg{fill:none;stroke:#2a3558;stroke-width:16;stroke-linecap:round}"
    ".g-val{fill:none;stroke:#0f9;stroke-width:16;stroke-linecap:round;stroke-dasharray:251.33;stroke-dashoffset:251.33;"
    "transition:stroke-dashoffset .8s ease,stroke .8s}"
    ".g-num{fill:#fff;font-size:34px;font-weight:bold;text-anchor:middle}"
    ".g-unit{fill:#888;font-size:12px;text-anchor:middle}.g-lim{fill:#666;font-size:11px;text-anchor:middle}"
    ".sub{color:#888;font-size:.85em;margin-top:4px}"
    ".tiles{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;margin:10px 0}"
    ".tile{background:#16213e;border-radius:10px;padding:12px 14px}.tile.wide{grid-column:span 2}"
    ".tile .l{color:#888;font-size:.8em;text-transform:uppercase;letter-spacing:.04em}"
    ".tile .v{font-size:1.4em;font-weight:bold;color:#0cf;margin-top:4px}"
    ".tile .s{color:#888;font-size:.8em;margin-top:2px}"
    ".c-g{color:#0f9!important}.c-o{color:#f90!important}.c-r{color:#f55!important}"
    ".qa{display:flex;flex-wrap:wrap;gap:16px 36px;align-items:center;margin:6px 0 14px}"
    ".swrow{display:flex;align-items:center;gap:12px}.swt{font-weight:bold;font-size:1.15em}.swt.sm{font-size:1em}"
    ".sw{position:relative;display:inline-block;width:50px;height:28px;flex:none}.sw.big{width:64px;height:34px}"
    ".sw input{opacity:0;width:0;height:0}"
    ".sl{position:absolute;inset:0;background:#3a4466;border-radius:34px;cursor:pointer;transition:.3s}"
    ".sl:before{content:'';position:absolute;height:22px;width:22px;left:3px;top:3px;background:#fff;border-radius:50%;transition:.3s}"
    ".sw.big .sl:before{height:28px;width:28px}"
    ".sw input:checked+.sl{background:#0f9}.sw input:checked+.sl:before{transform:translateX(22px)}"
    ".sw.big input:checked+.sl:before{transform:translateX(30px)}"
    ".sw input:disabled+.sl{opacity:.4;cursor:not-allowed}"
    ".seg{display:grid;grid-template-columns:repeat(10,1fr);gap:4px;margin:6px 0 4px}"
    ".seg button{padding:10px 0;background:#2a3558;color:#cde;border-radius:6px}"
    ".seg button.act{background:#0f9;color:#000}.seg button.pend{background:#f90;color:#000}"
    ".seg button:disabled{background:#222a40;color:#555}"
    ".tmr{font-size:1.6em;width:50px;text-align:center;opacity:.45}.tmr.act{opacity:1}"
    ".sel{padding:2px 6px;margin-left:8px;font-size:.85em;vertical-align:middle}"
    "a.lnk{color:#0cf;font-size:.8em;font-weight:normal;margin-left:8px}"
    ".slot{display:grid;grid-template-columns:auto 1fr;gap:10px 14px;align-items:center;"
    "background:#1b2748;border-radius:8px;padding:12px;margin:10px 0;border-left:4px solid #3a4466}"
    ".slot.en{border-left-color:#0f9}.slot .nr{font-weight:bold;color:#0cf}"
    ".days{display:flex;gap:4px;flex-wrap:wrap}.days label{cursor:pointer}"
    ".days input{display:none}.days span{display:inline-block;min-width:30px;text-align:center;padding:6px 4px;"
    "border-radius:6px;background:#2a3558;color:#9ab;font-size:.85em}"
    ".days input:checked+span{background:#0cf;color:#000;font-weight:bold}"
    ".sf{display:flex;gap:10px;flex-wrap:wrap;align-items:center}.sf input[type=time]{width:110px}"
    ".sf input[type=number]{width:80px}"
    ".pbar{background:#0e1730;border-radius:8px;height:26px;overflow:hidden;margin:14px 0 6px}"
    ".pbar div{height:100%;width:0;background:#0cf;color:#000;font-weight:bold;text-align:center;"
    "line-height:26px;transition:width .3s}.pbar div.ok{background:#0f9}.pbar div.err{background:#f55}"
    "code{color:#9cf}.hx td{font-family:monospace;padding:4px 8px}.hx tr.k{background:#1e3a2e}"
    "@media(max-width:600px){.tile.wide{grid-column:span 1}.row{flex-wrap:wrap}.row label{min-width:100%}"
    ".seg button{padding:12px 0}}"
    "</style></head><body>"
    "<nav><b>" + html_esc(cfg.hostname) + "</b>"
    "<a href='/'>Status</a><a href='/timer'>Heizzeiten</a><a href='/fuel'>Verbrauch</a><a href='/config'>Config</a>"
    "<a href='/update'>Update</a><a href='/dp'>Diagnose</a></nav>"
    "<div class='w'><h1>" + title + "</h1>";
}
String WF() { return "</div></body></html>"; }

// ============================================================
//  Dashboard – Live-Update per /api alle 2 s
// ============================================================
static const char DASH_HTML[] PROGMEM = R"HTML(
<div class='hdr'>
  <span id='st' class='pill'>---</span>
  <span id='bl' class='pill sm'>BLE ---</span>
  <span id='mqp' class='pill sm'>MQTT ---</span>
  <span id='tkp' class='pill sm off' style='display:none'>Tank fast leer</span>
  <span class='live'><i id='dot'></i><span id='age'>verbinde...</span></span>
</div>
<div id='dash' class='gauges'>
  <div class='card gc'><h3>Raumtemperatur</h3>
    <svg viewBox='0 0 200 125' class='gauge'>
      <path d='M20,105 A80,80 0 0 1 180,105' class='g-bg'/>
      <path id='gr' d='M20,105 A80,80 0 0 1 180,105' class='g-val'/>
      <text x='100' y='88' class='g-num' id='grt'>--</text>
      <text x='100' y='106' class='g-unit'>°C</text>
      <text x='20' y='122' class='g-lim'>-20</text><text x='180' y='122' class='g-lim'>40</text>
    </svg><div class='sub' id='grs'>&nbsp;</div></div>
  <div class='card gc'><h3>Ausblastemperatur</h3>
    <svg viewBox='0 0 200 125' class='gauge'>
      <path d='M20,105 A80,80 0 0 1 180,105' class='g-bg'/>
      <path id='ge' d='M20,105 A80,80 0 0 1 180,105' class='g-val'/>
      <text x='100' y='88' class='g-num' id='get'>--</text>
      <text x='100' y='106' class='g-unit'>°C</text>
      <text x='20' y='122' class='g-lim'>0</text><text x='180' y='122' class='g-lim'>250</text>
    </svg><div class='sub' id='ges'>&nbsp;</div></div>
  <div class='card gc'><h3>Leistungsstufe</h3>
    <svg viewBox='0 0 200 125' class='gauge'>
      <path d='M20,105 A80,80 0 0 1 180,105' class='g-bg'/>
      <path id='gl' d='M20,105 A80,80 0 0 1 180,105' class='g-val'/>
      <text x='100' y='88' class='g-num' id='glt'>--</text>
      <text x='100' y='106' class='g-unit'>von 10</text>
      <text x='20' y='122' class='g-lim'>0</text><text x='180' y='122' class='g-lim'>10</text>
    </svg><div class='sub' id='gls'>&nbsp;</div></div>
</div>
<div class='tiles'>
  <div class='tile'><div class='l'>Heizleistung</div><div class='v' id='kw'>--</div><div class='s' id='kws'></div></div>
  <div class='tile'><div class='l'>Diesel heute</div><div class='v' id='ft'>--</div><div class='s' id='fts'></div></div>
  <div class='tile'><div class='l'>Tank</div><div class='v' id='tk'>--</div><div class='s' id='tks'></div></div>
  <div class='tile'><div class='l'>Spannung</div><div class='v' id='v'>--</div><div class='s' id='vs'></div></div>
  <div class='tile'><div class='l'>Laufzeit aktuell</div><div class='v' id='rm'>--</div><div class='s' id='rms'></div></div>
  <div class='tile'><div class='l'>Betriebsstunden</div><div class='v' id='bh'>--</div><div class='s' id='bhs'></div></div>
  <div class='tile'><div class='l'>Laufzeit-Timer</div><div class='v' id='tlt'>--</div><div class='s' id='tlts'></div></div>
  <div class='tile wide'><div class='l'>Nächste Heizzeit</div><div class='v' id='nx'>--</div><div class='s' id='nxs'></div></div>
</div>
<div class='card'><h2>Steuerung</h2>
<div class='qa'>
  <div class='swrow'>
    <label class='sw big'><input type='checkbox' id='pw' onchange='pwSet(this.checked)'><span class='sl'></span></label>
    <div><div class='swt' id='pwt'>Heizung --</div><div class='sub' id='pws'>&nbsp;</div></div>
  </div>
</div>
<div class='swt sm'>Leistungsstufe</div>
<div class='seg' id='seg'></div>
<div class='sub' id='lvs'>&nbsp;</div>
<div class='qa' style='margin-top:16px'>
  <div class='swrow'>
    <span class='tmr' id='tico'>⏱</span>
    <div><div class='swt sm'>Laufzeit-Timer
      <select id='tmx' class='sel' onchange="tmHold=Date.now()+3000;cmd('tmax'+this.value)">%TOPTS%</select>
      <button id='tplus' class='sm' onclick="cmd('tplus')">+30 min</button></div>
      <div class='sub' id='tls'>&nbsp;</div></div>
  </div>
  <div class='swrow'>
    <label class='sw'><input type='checkbox' id='htsw' onchange="htHold=Date.now()+3000;cmd(this.checked?'ht_on':'ht_off')"><span class='sl'></span></label>
    <div><div class='swt sm'>Heizzeiten<a class='lnk' href='/timer'>bearbeiten</a></div>
      <div class='sub' id='hts'>&nbsp;</div></div>
  </div>
</div>
<div class='btns'>
  <button class='ghost' onclick="cmd('refresh')">Status abfragen</button>
  <button class='ghost' id='bleb' onclick="cmd(bleOn?'ble_off':'ble_on')">BLE trennen</button>
</div>
<div class='sub' id='cmsg'>&nbsp;</div></div>
<div class='card'><h2>System</h2><table>
<tr><td>Firmware</td><td id='fw'>-</td></tr>
<tr><td>WLAN</td><td id='ws'>-</td></tr>
<tr><td>IP</td><td id='ip'>-</td></tr>
<tr><td>WLAN-Signal</td><td id='wr'>-</td></tr>
<tr><td>Uhrzeit</td><td id='tm'>-</td></tr>
<tr><td>Bluetooth</td><td id='bs'>-</td></tr>
<tr><td>BLE-Verbindungen</td><td id='bc'>-</td></tr>
<tr><td>Letzte Antwort</td><td id='ag'>-</td></tr>
<tr><td>Letzter Neustart</td><td id='rr'>-</td></tr>
<tr><td>Freier Speicher</td><td id='hp'>-</td></tr>
<tr><td>Uptime</td><td id='up'>-</td></tr>
</table></div>
<script>
const L=251.33,$=i=>document.getElementById(i);
let last=0,pwHold=0,lvHold=0,tmHold=0,htHold=0,pendLv=0,bleOn=true;
let sh='';for(let i=1;i<=10;i++)sh+="<button id='l"+i+"' onclick='lvSet("+i+")'>"+i+"</button>";$('seg').innerHTML=sh;
function arc(id,f,col){const e=$(id);f=Math.max(0,Math.min(1,f));e.style.strokeDashoffset=L*(1-f);e.style.stroke=col;}
function cR(t){return t<5?'#4af':t<18?'#0cf':t<=26?'#0f9':'#f90'}
function cE(t){return t<60?'#0cf':t<200?'#f90':'#f55'}
function fm(m){return m>=60?Math.floor(m/60)+' h '+(m%60)+' min':m+' min'}
function fu(s){const d=Math.floor(s/86400),h=Math.floor(s%86400/3600),m=Math.floor(s%3600/60);return (d?d+' d ':'')+(d||h?h+' h ':'')+m+' min'}
const PWS=['Aus','Zündung läuft ...','Startphase ...','Heizt','Nachlauf – Brennkammer kühlt ab'];
function upd(d){last=Date.now();const ok=d.ok;$('dash').style.opacity=ok?1:.45;
 const st=$('st');st.textContent=ok?d.stt:(d.ble?'Warte auf Daten':'Keine Verbindung');
 st.className='pill '+(!ok?'p-off':d.st==3?'p-run':(d.st==1||d.st==2)?'p-warm':d.st==4?'p-cool':'p-stop');
 const bl=$('bl');bl.textContent='BLE '+d.bles+(d.ble&&d.brssi?' · '+d.brssi+' dBm':'');bl.className='pill sm '+(d.ble?'p-run':'p-off');
 const mq=$('mqp');mq.textContent=d.ap?'AP-Modus':'MQTT '+(d.mq?'verbunden':'getrennt');mq.className='pill sm '+(d.mq?'p-run':d.ap?'p-warm':'p-off');
 if(ok){arc('gr',(d.rt+20)/60,cR(d.rt));$('grt').textContent=d.rt;
  $('grs').textContent=d.rt<5?'Frostig':d.rt<18?'Kühl':d.rt<=26?'Angenehm':'Warm';
  arc('ge',d.ex/250,cE(d.ex));$('get').textContent=d.ex;$('ges').textContent=d.on?'Heizt':d.ex>60?'Kühlt ab':'Kalt';
  arc('gl',d.lv/10,'#0f9');$('glt').textContent=d.lv;$('gls').textContent=(d.on?'Aktuelle Stufe':'Eingestellte Stufe')+' · ca. '+d.kwl.toFixed(1)+' kW';}
 else{['gr','ge','gl'].forEach(i=>arc(i,0,'#0f9'));['grt','get','glt'].forEach(i=>$(i).textContent='--');['grs','ges','gls'].forEach(i=>$(i).innerHTML='&nbsp;');}
 $('kw').textContent=d.kw>0?'ca. '+d.kw.toFixed(1)+' kW':'--';$('kw').className='v '+(d.kw>0?'c-g':'');
 $('kws').textContent=d.kw>0?'Diesel ca. '+d.lph.toFixed(2)+' l/h':'Heizung aus';
 $('ft').textContent=d.ft.toFixed(2)+' l';$('fts').textContent='Wärme '+d.et.toFixed(1)+' kWh · gesamt '+d.fT.toFixed(1)+' l';
 const tk=$('tk');
 if(!d.tkc){tk.textContent='--';tk.className='v';$('tks').innerHTML="<a class='lnk' style='margin:0' href='/fuel'>Tank einrichten</a>";}
 else if(d.tk==null){tk.textContent='unbekannt';tk.className='v';$('tks').innerHTML="<a class='lnk' style='margin:0' href='/fuel'>Tankstand eintragen</a>";}
 else{tk.textContent=d.tk.toFixed(1)+' l · '+d.tkp+' %';tk.className='v '+(d.tkw?'c-r':d.tkp<35?'c-o':'c-g');
  $('tks').textContent=d.trh!=null?'reicht noch ca. '+fm(Math.round(d.trh*60))+(d.on?'':' (bei Stufe '+d.lv+')'):'';}
 $('tkp').style.display=d.tkw?'':'none';
 const v=$('v');v.textContent=ok?d.v.toFixed(1)+' V':'--';v.className='v '+(!ok?'':d.v<11?'c-r':d.v<11.8?'c-o':'c-g');
 $('vs').textContent=!ok?'':d.v<11?'Batterie sehr schwach':d.v<11.8?'Spannung knapp':'OK';
 $('rm').textContent=d.on?fm(d.rm):'--';$('rms').textContent=d.on?'seit dem Start':'Heizung aus';
 $('bh').textContent=(d.bh/10).toFixed(1)+' h';$('bhs').textContent=d.sc+' Starts';
 const tl=d.tl;$('tlt').textContent=!d.tmax?'Aus':tl!=null?fm(tl):d.tmaxt;$('tlt').className='v '+(tl!=null&&tl<=10?'c-r':'');
 $('tlts').textContent=!d.tmax?'unbegrenzt':tl!=null?'bis zur Abschaltung':'max. Laufzeit';
 $('nx').textContent=d.nx;$('nxs').textContent=d.tok?'':'Zeit kommt per NTP, sobald WLAN verbunden ist';
 if(Date.now()>pwHold)$('pw').checked=ok&&d.on;$('pw').disabled=!d.ble||!ok;
 $('pwt').textContent='Heizung '+(!ok?'--':d.on?'EIN':'AUS');$('pwt').className='swt '+(ok&&d.on?'c-g':'');
 $('pws').textContent=Date.now()<=pwHold?'Schalte ...':ok?(PWS[d.st]||d.stt)+(d.st==3?' auf Stufe '+d.lv:''):'Keine Daten von der Heizung';
 for(let i=1;i<=10;i++){const b=$('l'+i);b.disabled=!d.ble;b.className=(Date.now()<=lvHold&&pendLv==i)?'pend':(ok&&d.lv==i?'act':'');}
 $('lvs').innerHTML=Date.now()<=lvHold?'Setze Stufe '+pendLv+' ...':'&nbsp;';
 if(Date.now()>tmHold)$('tmx').value=d.tmax;$('tico').className='tmr'+(tl!=null?' act':'');$('tplus').disabled=tl==null;
 $('tls').textContent=!d.tmax?'Heizung läuft unbegrenzt':tl!=null?'Abschaltung in '+fm(tl):'Schaltet nach '+d.tmaxt+' Laufzeit ab';
 if(Date.now()>htHold)$('htsw').checked=d.ht;$('hts').textContent=d.nx;
 bleOn=d.blen;$('bleb').textContent=d.blen?'BLE trennen (Handy-App)':'BLE wieder verbinden';
 $('fw').textContent=d.fw;$('ws').textContent=d.ap?'AP-Modus (Dieselheizung)':d.ssid;$('ip').textContent=d.ip;
 $('wr').textContent=d.ap?'-':d.wr+' dBm';$('tm').textContent=d.tok?d.now:'nicht synchron';
 $('bs').textContent=d.bles+(d.ble?' · '+d.brssi+' dBm':'')+' · '+d.mac;
 $('bc').textContent=d.bc+' OK / '+d.bf+' fehlgeschlagen';$('ag').textContent=d.age>=0?'vor '+d.age+' s':'-';
 $('rr').textContent=d.rr;$('hp').textContent=d.hp+' kB';$('up').textContent=fu(d.up);}
function pwSet(on){pwHold=Date.now()+6000;cmd(on?'on':'off');}
function lvSet(l){pendLv=l;lvHold=Date.now()+5000;cmd('lv'+l);}
async function cmd(a){$('cmsg').textContent='Sende ...';
 try{const r=await fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'a='+a});
  const j=await r.json();$('cmsg').textContent=j.ok?'Befehl gesendet':'Befehl nicht ausgeführt'+(j.msg?': '+j.msg:'');}
 catch(e){$('cmsg').textContent='Fehler beim Senden';}setTimeout(poll1,1800);}
async function poll1(){try{const r=await fetch('/api',{cache:'no-store'});upd(await r.json());}catch(e){}}
async function poll(){await poll1();setTimeout(poll,2000);}
setInterval(()=>{const a=last?Math.round((Date.now()-last)/1000):-1;$('age').textContent=a<0?'verbinde ...':a<5?'live':'vor '+a+' s';
 $('dot').className=a>=0&&a<5?'on':'';},1000);
poll();
</script>
)HTML";

void handle_root() {
  String dash = FPSTR(DASH_HTML);
  String topts;
  for (uint16_t v : TIMER_OPTS) topts += "<option value='" + String(v) + "'>" + timer_label(v) + "</option>";
  dash.replace("%TOPTS%", topts);
  String p = WH("Standheizung");
  p += dash;
  p += WF();
  web_server.send(200, "text/html", p);
}

void handle_api() {
  HeaterState h;
  hs_snapshot(h);
  bool valid = data_valid();
  int age = have_data ? (int)((millis() - last_rx_ms) / 1000) : -1;
  String ip = ap_mode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  char now_s[8] = "";
  if (time_ok()) {
    time_t now = time(nullptr);
    struct tm lt;
    localtime_r(&now, &lt);
    strftime(now_s, sizeof(now_s), "%H:%M", &lt);
  }
  String j = "{";
  j += "\"ok\":" + String(valid ? "true" : "false");
  j += ",\"ble\":" + String(ble_connected ? "true" : "false");
  j += ",\"blen\":" + String(ble_enabled ? "true" : "false");
  j += ",\"bles\":\"" + json_esc(ble_state_txt) + "\"";
  j += ",\"brssi\":" + String(ble_connected ? ble_rssi : 0);
  j += ",\"mac\":\"" + json_esc(cfg.heater_mac) + "\"";
  j += ",\"st\":" + String(h.status);
  j += ",\"stt\":\"" + String(status_text(h.status)) + "\"";
  j += ",\"on\":" + String(valid && status_is_on(h.status) ? "true" : "false");
  j += ",\"lv\":" + String(h.level);
  j += ",\"v\":" + String(h.voltage, 1);
  j += ",\"ex\":" + String(h.exhaust);
  j += ",\"rt\":" + String(h.room);
  j += ",\"age\":" + String(age);
  j += ",\"rm\":" + String(run_on ? run_secs / 60 : 0);
  j += ",\"bh\":" + String(stat_run_s / 360);           // Zehntelstunden
  j += ",\"sc\":" + String(stat_starts);
  j += ",\"tmax\":" + String(cfg.max_run_min);
  j += ",\"tmaxt\":\"" + timer_label(cfg.max_run_min) + "\"";
  j += ",\"tl\":" + (timer_left_min >= 0 ? String(timer_left_min) : String("null"));
  j += ",\"ht\":" + String(cfg.sched_enabled ? "true" : "false");
  j += ",\"nx\":\"" + json_esc(sched_text().c_str()) + "\"";
  j += ",\"tok\":" + String(time_ok() ? "true" : "false");
  j += ",\"now\":\"" + String(now_s) + "\"";
  j += ",\"ap\":" + String(ap_mode ? "true" : "false");
  j += ",\"mq\":" + String(mqtt.connected() ? "true" : "false");
  j += ",\"ssid\":\"" + json_esc(WiFi.SSID().c_str()) + "\"";
  j += ",\"ip\":\"" + ip + "\"";
  j += ",\"wr\":" + String(ap_mode ? 0 : WiFi.RSSI());
  j += ",\"bc\":" + String(ble_connect_count) + ",\"bf\":" + String(ble_fail_count);
  j += ",\"rr\":\"" + String(reset_reason_txt()) + "\"";
  j += ",\"hp\":" + String(ESP.getFreeHeap() / 1024);
  j += ",\"up\":" + String(millis() / 1000);
  float lph = cur_lph();
  j += ",\"kw\":" + String(heat_kw(lph), 2);
  j += ",\"lph\":" + String(lph, 3);
  j += ",\"kwl\":" + String(heat_kw(fuel_lph(h.level ? h.level : 1)), 2);   // kW der eingestellten Stufe
  j += ",\"ft\":" + String(fuel_today_l, 2) + ",\"fT\":" + String(fuel_total_l, 1);
  j += ",\"et\":" + String(heat_today_kwh, 1) + ",\"eT\":" + String(heat_total_kwh, 0);
  j += ",\"tkc\":" + String(cfg.tank_cap, 1);
  j += ",\"tk\":" + (tank_known() ? String(tank_l, 1) : String("null"));
  j += ",\"tkp\":" + (tank_known() ? String(tank_pct(), 0) : String("null"));
  j += ",\"trh\":" + (tank_known() ? String(tank_hours(), 1) : String("null"));
  j += ",\"tkw\":" + String(tank_known() && tank_pct() < cfg.tank_warn ? "true" : "false");
  j += ",\"fw\":\"" FW_VERSION "\"";
  j += "}";
  web_server.send(200, "application/json", j);
}

void handle_cmd() {
  String a = web_server.arg("a");
  bool ok = true;
  String msg;
  if      (a == "on")      { ok = heater_power(true, "Web");  if (!ok) msg = "Heizung nicht verbunden"; }
  else if (a == "off")     { ok = heater_power(false, "Web"); if (!ok) msg = "Heizung nicht verbunden"; }
  else if (a == "refresh") pending_refresh = true;
  else if (a.startsWith("lv"))   { ok = heater_level(a.substring(2).toInt(), "Web"); if (!ok) msg = "Heizung nicht verbunden"; }
  else if (a.startsWith("tmax")) ok = set_max_run(a.substring(4).toInt(), "Web");
  else if (a == "tplus")   { ok = timer_extend(30, "Web"); if (!ok) msg = "Timer läuft gerade nicht"; }
  else if (a == "ht_on")   set_sched_enabled(true, "Web");
  else if (a == "ht_off")  set_sched_enabled(false, "Web");
  else if (a == "ble_on")  set_ble_enabled(true, "Web");
  else if (a == "ble_off") set_ble_enabled(false, "Web");
  else { ok = false; msg = "unbekannter Befehl"; }
  web_server.send(200, "application/json",
    String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":\"" + json_esc(msg.c_str()) + "\"}");
}

// WLAN-Suche: Cache; "?start=1" startet eine neue (asynchrone) Suche
void handle_api_scan() {
  if (web_server.hasArg("start")) {
    if (!scan_running) {
      ble_hold_until = millis() + 25000;
      for (uint32_t t0 = millis(); ble_connecting && millis() - t0 < 12000; ) { delay(100); esp_task_wdt_reset(); }
      web_server.send(200, "application/json", "{\"started\":true}");
      delay(150);
      scan_running    = true;
      scan_started_ms = millis();
      WiFi.scanNetworks(true, true, false, 120);
    } else {
      web_server.send(200, "application/json", "{\"started\":false}");
    }
    return;
  }
  String j = String("{\"running\":") + (scan_running ? "true" : "false") + ",\"nets\":[";
  for (int i = 0; i < scan_count; i++) {
    if (i) j += ",";
    j += "{\"ssid\":\"" + json_esc(scan_list[i].ssid) + "\",\"rssi\":" + String(scan_list[i].rssi) +
         ",\"open\":" + (scan_list[i].open ? "true" : "false") + "}";
  }
  j += "]}";
  web_server.send(200, "application/json", j);
}

// ============================================================
//  Heizzeiten-Seite
// ============================================================
void handle_timer_get() {
  String p = WH("Heizzeiten");
  if (web_server.hasArg("ok")) p += "<div class='card' style='border-left:4px solid #0f9'>Gespeichert.</div>";
  String now_s = "nicht synchron (kein WLAN/NTP)";
  if (time_ok()) {
    time_t now = time(nullptr);
    struct tm lt;
    localtime_r(&now, &lt);
    now_s = String(DAY_SHORT[(lt.tm_wday + 6) % 7]) + " " + hm(lt.tm_hour, lt.tm_min);
  }
  p += "<form method='POST' action='/timer'><div class='card'>"
       "<div class='swrow'><label class='sw big'><input type='checkbox' name='on'" +
       String(cfg.sched_enabled ? " checked" : "") + "><span class='sl'></span></label>"
       "<div><div class='swt'>Heizzeiten aktiv</div><div class='sub'>Uhrzeit am Gerät: " + now_s +
       " · Nächste: " + html_esc(sched_text().c_str()) + "</div></div></div>"
       "<p class='sub'>Zur Startzeit wird die Heizung eingeschaltet (und optional die Stufe gesetzt), nach Ablauf "
       "der Dauer wieder ausgeschaltet. War die Heizung zum Start schon an, bleibt sie am Ende an. "
       "Manuelles Ausschalten beendet die laufende Heizzeit. Der Laufzeit-Timer gilt zusätzlich.</p></div>";
  for (int i = 0; i < SLOT_N; i++) {
    const Slot& s = slots[i];
    String n = String(i);
    p += "<div class='slot" + String(s.en ? " en" : "") + "' id='s" + n + "'>"
         "<label class='sw'><input type='checkbox' name='en" + n + "'" + (s.en ? " checked" : "") +
         " onchange=\"this.closest('.slot').classList.toggle('en',this.checked)\"><span class='sl'></span></label>"
         "<div class='sf'><span class='nr'>Heizzeit " + String(i + 1) + "</span>"
         "<button type='button' class='sm ghost' onclick='dd(" + n + ",31)'>Mo–Fr</button>"
         "<button type='button' class='sm ghost' onclick='dd(" + n + ",96)'>Sa–So</button>"
         "<button type='button' class='sm ghost' onclick='dd(" + n + ",127)'>täglich</button></div>"
         "<span></span><div class='days'>";
    for (int d = 0; d < 7; d++) {
      p += "<label><input type='checkbox' name='d" + n + "_" + String(d) + "'" +
           ((s.days & (1 << d)) ? " checked" : "") + "><span>" + DAY_SHORT[d] + "</span></label>";
    }
    p += "</div><span></span><div class='sf'>"
         "<label>Start <input type='time' name='t" + n + "' value='" + hm(s.hh, s.mm) + "' required></label>"
         "<label>Dauer <input type='number' name='du" + n + "' min='5' max='720' step='5' value='" + String(s.dur) + "'> min</label>"
         "<label>Stufe <select name='lv" + n + "'><option value='0'>unverändert</option>";
    for (int l = 1; l <= 10; l++)
      p += "<option value='" + String(l) + "'" + (s.lvl == l ? " selected" : "") + ">" + String(l) + "</option>";
    p += "</select></label></div></div>";
  }
  p += "<input type='submit' value='Speichern'></form>"
       "<script>function dd(n,m){for(let d=0;d<7;d++)document.querySelector(\"[name='d\"+n+\"_\"+d+\"']\").checked=!!(m&(1<<d));}</script>";
  p += WF();
  web_server.send(200, "text/html", p);
}

void handle_timer_post() {
  for (int i = 0; i < SLOT_N; i++) {
    String n = String(i);
    Slot& s = slots[i];
    s.en = web_server.hasArg("en" + n) ? 1 : 0;
    s.days = 0;
    for (int d = 0; d < 7; d++) if (web_server.hasArg("d" + n + "_" + String(d))) s.days |= (1 << d);
    String t = web_server.arg("t" + n);
    if (t.length() >= 5) {
      int hh = t.substring(0, 2).toInt(), mm = t.substring(3, 5).toInt();
      if (hh >= 0 && hh < 24 && mm >= 0 && mm < 60) { s.hh = hh; s.mm = mm; }
    }
    int du = web_server.arg("du" + n).toInt();
    s.dur = constrain(du, 5, 720);
    int lv = web_server.arg("lv" + n).toInt();
    s.lvl = (lv >= 0 && lv <= 10) ? lv : 0;
  }
  bool on = web_server.hasArg("on");
  if (!on && sched_idx >= 0) sched_cancel("Heizzeiten deaktiviert");
  cfg.sched_enabled = on;
  slots_save();
  log_event("Web: Heizzeiten gespeichert (%s)", on ? "aktiv" : "inaktiv");
  web_server.sendHeader("Location", "/timer?ok=1");
  web_server.send(303);
}

// ============================================================
//  Verbrauch / Tank
// ============================================================
String fuel_msg;   // Meldung nach einer Aktion (wird einmal angezeigt)

String fmt_h(float h) {
  if (h < 0) return "–";
  int m = (int)(h * 60 + 0.5f);
  return m >= 60 ? String(m / 60) + " h " + String(m % 60) + " min" : String(m) + " min";
}

void handle_fuel_get() {
  String p = WH("Verbrauch");
  if (fuel_msg.length()) {
    p += "<div class='card' style='border-left:4px solid #0f9'>" + html_esc(fuel_msg.c_str()) + "</div>";
    fuel_msg = "";
  }
  float lph = cur_lph();
  p += "<div class='card'><h2>Aktuell</h2><table>"
       "<tr><td>Heizleistung</td><td>" + (lph > 0 ? "ca. " + String(heat_kw(lph), 1) + " kW" : String("– (aus)")) + "</td></tr>"
       "<tr><td>Dieselverbrauch</td><td>" + (lph > 0 ? "ca. " + String(lph, 2) + " l/h" : String("–")) + "</td></tr>"
       "<tr><td>Diesel heute / gesamt</td><td>" + String(fuel_today_l, 2) + " l / " + String(fuel_total_l, 1) + " l</td></tr>"
       "<tr><td>Wärme heute / gesamt</td><td>" + String(heat_today_kwh, 1) + " kWh / " + String(heat_total_kwh, 0) + " kWh</td></tr>";
  if (tank_enabled()) {
    p += "<tr><td>Tank</td><td>" + (tank_known() ? String(tank_l, 1) + " von " + String(cfg.tank_cap, 1) + " l (" +
         String(tank_pct(), 0) + " %), reicht noch ca. " + fmt_h(tank_hours()) : String("unbekannt – bitte unten eintragen")) + "</td></tr>"
         "<tr><td>Berechnet seit Volltanken</td><td>" + (since_full_l >= 0 ? String(since_full_l, 2) + " l" : String("– (noch nie voll getankt)")) + "</td></tr>";
  }
  if (last_cal_factor > 0)
    p += "<tr><td>Letzter Korrekturfaktor</td><td>" + String(last_cal_factor, 2) + "</td></tr>";
  p += "</table><p class='sub'>Die Werte sind eine <b>Schätzung</b> aus der Leistungsstufe (linear zwischen dem Verbrauch "
       "bei Stufe 1 und 10, Heizwert Diesel 9,9 kWh/l × Wirkungsgrad). Zündung und Startphase zählen wie Stufe 1. "
       "Mit der Kalibrierung beim Tanken wird die Schätzung genauer.</p></div>";

  if (tank_enabled()) {
    p += "<div class='card'><h2>Tanken</h2>"
         "<form method='POST' action='/fuel'><input type='hidden' name='a' value='refill'>"
         "<div class='row'><label>Nachgetankt (l)</label><input name='add' type='number' min='0' step='0.01' placeholder='z. B. 4.35'></div>"
         "<div class='row'><label>Bis voll getankt</label><input type='checkbox' name='full' checked></div>"
         "<div class='row'><label>Verbrauch kalibrieren</label><input type='checkbox' name='cal'></div>"
         "<p class='sub'>Kalibrierung: Einmal voll tanken (Häkchen „bis voll“), Heizung laufen lassen, beim nächsten Volltanken "
         "die nachgetankte Menge eintragen und „kalibrieren“ anhaken. Die Verbrauchswerte werden dann mit dem Verhältnis "
         "echt/berechnet korrigiert (mind. 0,5 l Verbrauch, Faktor 0,5–2,0).</p>"
         "<input type='submit' value='Tanken übernehmen'></form>"
         "<form method='POST' action='/fuel' style='margin-top:16px'><input type='hidden' name='a' value='set'>"
         "<div class='row'><label>Tankstand jetzt (l)</label><input name='lit' type='number' min='0' max='" + String(cfg.tank_cap, 1) +
         "' step='0.1' value='" + (tank_known() ? String(tank_l, 1) : String("")) + "'></div>"
         "<button>Tankstand setzen</button></form></div>";
  }

  p += "<div class='card'><h2>Einstellungen</h2><form method='POST' action='/fuel'><input type='hidden' name='a' value='cfg'>"
       "<div class='row'><label>Verbrauch Stufe 1 (l/h)</label><input name='fmin' type='number' min='0.02' max='3' step='0.001' value='" + String(cfg.fuel_min, 3) + "'></div>"
       "<div class='row'><label>Verbrauch Stufe 10 (l/h)</label><input name='fmax' type='number' min='0.02' max='3' step='0.001' value='" + String(cfg.fuel_max, 3) + "'></div>"
       "<div class='row'><label>Wirkungsgrad (%)</label><input name='eff' type='number' min='50' max='100' value='" + String(cfg.efficiency) + "'></div>"
       "<div class='row'><label>Tankinhalt (l, 0 = aus)</label><input name='tcap' type='number' min='0' max='500' step='0.5' value='" + String(cfg.tank_cap, 1) + "'></div>"
       "<div class='row'><label>Warnung unter (%)</label><input name='twarn' type='number' min='0' max='90' value='" + String(cfg.tank_warn) + "'></div>"
       "<p class='sub'>Den Verbrauch findest du auf dem Typenschild oder in der Anleitung (z. B. 0,16–0,62 l/h). "
       "Standard: 0,16 / 0,62 l/h, 85 %.</p>"
       "<input type='submit' value='Speichern'></form></div>";

  p += "<div class='card'><h2>Schätzung je Stufe</h2><table><tr><th>Stufe</th><th>Diesel</th><th>Heizleistung</th>" +
       String(tank_enabled() ? "<th>Voller Tank reicht</th>" : "") + "</tr>";
  for (int l = 1; l <= 10; l++) {
    float r = fuel_lph(l);
    p += "<tr><td>" + String(l) + "</td><td>" + String(r, 2) + " l/h</td><td>" + String(heat_kw(r), 1) + " kW</td>" +
         (tank_enabled() ? "<td>" + fmt_h(cfg.tank_cap / r) + "</td>" : String("")) + "</tr>";
  }
  p += "</table></div>"
       "<div class='card'><h2>Zähler zurücksetzen</h2>"
       "<form method='POST' action='/fuel' onsubmit=\"return confirm('Diesel- und Wärmezähler auf 0 setzen?')\">"
       "<input type='hidden' name='a' value='reset'><button class='red'>Diesel/Wärme zurücksetzen</button></form></div>";
  p += WF();
  web_server.send(200, "text/html", p);
}

float arg_float(const char* n) {
  String s = web_server.arg(n);
  s.replace(",", ".");
  s.trim();
  return s.length() ? s.toFloat() : -1;
}

void handle_fuel_post() {
  String a = web_server.arg("a");
  if (a == "refill") {
    float add = arg_float("add");
    fuel_msg = tank_refill(add > 0 ? add : 0, web_server.hasArg("full"), web_server.hasArg("cal"), "Web");
  } else if (a == "set") {
    float l = arg_float("lit");
    fuel_msg = tank_set(l, "Web") ? "Tankstand gesetzt." : "Ungültiger Tankstand.";
  } else if (a == "cfg") {
    float fmin = arg_float("fmin"), fmax = arg_float("fmax"), cap = arg_float("tcap");
    int eff = web_server.arg("eff").toInt(), warn = web_server.arg("twarn").toInt();
    if (fmin > 0.01f && fmax >= fmin && fmax < 5 && eff >= 50 && eff <= 100 && cap >= 0 && cap <= 500 && warn >= 0 && warn <= 90) {
      bool cap_changed = fabsf(cap - cfg.tank_cap) > 0.01f;
      cfg.fuel_min = fmin; cfg.fuel_max = fmax; cfg.efficiency = eff; cfg.tank_warn = warn;
      cfg.tank_cap = cap;
      if (cap <= 0) { tank_l = -1; since_full_l = -1; }
      else if (cap_changed) { tank_l = -1; since_full_l = -1; }   // neuer Tank: Stand unbekannt
      fuel_cfg_save();
      stats_save();
      ha_done = false;                 // HA-Discovery mit/ohne Tank neu senden
      fuel_msg = "Einstellungen gespeichert." + String(cap > 0 && cap_changed ? " Bitte jetzt den Tankstand eintragen." : "");
      log_event("Web: Verbrauchseinstellungen gespeichert");
    } else {
      fuel_msg = "Ungültige Werte – nichts gespeichert (Stufe 10 muss ≥ Stufe 1 sein).";
    }
  } else if (a == "reset") {
    fuel_total_l = fuel_today_l = heat_total_kwh = heat_today_kwh = 0;
    stats_save();
    fuel_msg = "Diesel- und Wärmezähler zurückgesetzt.";
    log_event("Web: Diesel-/Wärmezähler zurückgesetzt");
  }
  web_server.sendHeader("Location", "/fuel");
  web_server.send(303);
}

// ============================================================
//  Konfiguration
// ============================================================
void handle_config_get() {
  String topts;
  for (uint16_t v : TIMER_OPTS)
    topts += "<option value='" + String(v) + "'" + (cfg.max_run_min == v ? " selected" : "") + ">" + timer_label(v) + "</option>";
  String p = WH("Konfiguration");
  p += "<form method='POST' action='/config'>"
       "<div class='card'><h2>WLAN</h2>"
       "<div class='row'><label>SSID</label><input id='ssid' name='ssid' value='" + html_esc(cfg.ssid) + "'></div>"
       "<div class='row'><label>Netzwerke</label>"
       "<button type='button' id='scanbtn' onclick='scan()'>Neu suchen</button>"
       "<select id='nets' onchange=\"if(this.value)document.getElementById('ssid').value=this.value\">" + scan_options_html() + "</select></div>"
       "<div class='row'><label>Passwort</label><input name='wp' type='password' placeholder='(unverändert)'></div>"
       "<p class='sub'>Fallback-WLANs aus secrets.h: " + String(FIXED_SSID[0] || FIXED_SSID2[0] ? "vorhanden" : "keine") + "</p>"
       "</div><div class='card'><h2>MQTT (ioBroker)</h2>"
       "<div class='row'><label>Broker</label><input name='mh' value='" + html_esc(cfg.mqtt_host) + "'></div>"
       "<div class='row'><label>Port</label><input name='mp' type='number' value='" + String(cfg.mqtt_port) + "'></div>"
       "<div class='row'><label>User</label><input name='mu' value='" + html_esc(cfg.mqtt_user) + "'></div>"
       "<div class='row'><label>Passwort</label><input name='mpw' type='password' placeholder='(unverändert)'></div>"
       "<div class='row'><label>Topic-Präfix</label><input name='mt' value='" + html_esc(cfg.mqtt_topic) + "'></div>"
       "<div class='row'><label>Heartbeat (s)</label><input name='pi' type='number' min='5' value='" + String(cfg.publish_interval) + "'></div>"
       "<div class='row'><label>Home-Assistant-Discovery</label><input type='checkbox' name='ha'" + String(cfg.ha_discovery ? " checked" : "") + "></div>"
       "</div><div class='card'><h2>Heizung</h2>"
       "<div class='row'><label>BLE-MAC der Heizung</label><input name='mac' value='" + html_esc(cfg.heater_mac) + "' placeholder='AA:BB:CC:DD:EE:FF'></div>"
       "<div class='row'><label>Statusabfrage (s)</label><input name='po' type='number' min='3' value='" + String(cfg.poll_interval) + "'></div>"
       "<div class='row'><label>Laufzeit-Timer (max.)</label><select name='mr'>" + topts + "</select></div>"
       "<div class='row'><label>BLE beim Start aktiv</label><input type='checkbox' name='ba'" + String(cfg.ble_autostart ? " checked" : "") + "></div>"
       "</div><div class='card'><h2>Gerät</h2>"
       "<div class='row'><label>Hostname</label><input name='hn' value='" + html_esc(cfg.hostname) + "'></div>"
       "</div><input type='submit' value='Speichern und Neustart'></form>"
       "<div class='card'><h2>Statistik</h2><p class='sub'>Betriebsstunden " + String(stat_run_s / 3600.0f, 1) +
       " h, " + String(stat_starts) + " Starts.</p>"
       "<form method='POST' action='/stats_reset' onsubmit=\"return confirm('Betriebsstunden und Starts auf 0 setzen?')\">"
       "<button class='red'>Statistik zurücksetzen</button></form></div>"
       "<script>"
       "function ft(u){var c=new AbortController();setTimeout(function(){c.abort()},3000);return fetch(u,{signal:c.signal});}"
       "function sleep(ms){return new Promise(function(r){setTimeout(r,ms)});}"
       "function render(j){var s=document.getElementById('nets');s.options.length=0;"
       "s.add(new Option('-- '+j.nets.length+' Netzwerke --',''));"
       "j.nets.forEach(function(n){s.add(new Option(n.ssid+'  ('+n.rssi+' dBm'+(n.open?', offen':'')+')',n.ssid));});}"
       "async function scan(){var b=document.getElementById('scanbtn'),s=document.getElementById('nets');"
       "b.disabled=true;b.innerText='Suche...';s.options.length=0;"
       "s.add(new Option('-- Suche läuft, Verbindung kann kurz abbrechen --',''));"
       "try{await ft('/api/scan?start=1');}catch(e){}"
       "for(var i=0;i<20;i++){await sleep(2000);"
       "try{var j=await (await ft('/api/scan')).json();if(!j.running){render(j);break;}}catch(e){}}"
       "b.disabled=false;b.innerText='Neu suchen';}"
       "</script>" + WF();
  web_server.send(200, "text/html", p);
}

void handle_config_post() {
  if (web_server.hasArg("ssid")) { String s = web_server.arg("ssid"); s.trim(); strlcpy(cfg.ssid, s.c_str(), sizeof(cfg.ssid)); }
  if (web_server.hasArg("mh"))  { String s = web_server.arg("mh"); s.trim(); strlcpy(cfg.mqtt_host, s.c_str(), sizeof(cfg.mqtt_host)); }
  if (web_server.hasArg("mu"))  strlcpy(cfg.mqtt_user,  web_server.arg("mu").c_str(), sizeof(cfg.mqtt_user));
  if (web_server.hasArg("mt"))  { String s = web_server.arg("mt"); s.trim(); if (s.length()) strlcpy(cfg.mqtt_topic, s.c_str(), sizeof(cfg.mqtt_topic)); }
  if (web_server.hasArg("hn"))  { String s = web_server.arg("hn"); s.trim(); if (s.length()) strlcpy(cfg.hostname, s.c_str(), sizeof(cfg.hostname)); }
  if (web_server.hasArg("mac")) {
    String s = web_server.arg("mac"); s.trim(); s.toUpperCase(); s.replace("-", ":");
    strlcpy(cfg.heater_mac, s.c_str(), sizeof(cfg.heater_mac));
  }
  String w = web_server.arg("wp");  if (w.length()) strlcpy(cfg.wifi_pass, w.c_str(), sizeof(cfg.wifi_pass));
  String m = web_server.arg("mpw"); if (m.length()) strlcpy(cfg.mqtt_pass, m.c_str(), sizeof(cfg.mqtt_pass));
  if (web_server.hasArg("mp")) cfg.mqtt_port        = web_server.arg("mp").toInt();
  if (web_server.hasArg("pi")) cfg.publish_interval = max(5L, web_server.arg("pi").toInt());
  if (web_server.hasArg("po")) cfg.poll_interval    = max(3L, web_server.arg("po").toInt());
  if (web_server.hasArg("mr") && timer_valid(web_server.arg("mr").toInt())) cfg.max_run_min = web_server.arg("mr").toInt();
  cfg.ha_discovery  = web_server.hasArg("ha");
  cfg.ble_autostart = web_server.hasArg("ba");
  config_save();
  stats_save();
  log_event("Web: Konfiguration gespeichert – Neustart");
  web_server.send(200, "text/html", WH("Gespeichert") +
    "<div class='card'>Gespeichert. Neustart ... die Seite lädt in 8 s neu.</div>"
    "<script>setTimeout(()=>location.href='/',8000)</script>" + WF());
  delay(1500);
  ESP.restart();
}

void handle_stats_reset() {
  stat_run_s = 0;
  stat_starts = 0;
  stats_save();
  log_event("Web: Statistik zurückgesetzt");
  web_server.sendHeader("Location", "/config");
  web_server.send(303);
}

// ============================================================
//  Diagnose
// ============================================================
void handle_dp_page() {
  uint8_t fr[32];
  uint8_t fl;
  uint32_t fc;
  taskENTER_CRITICAL(&hs_mux);
  fl = last_frame_len;
  fc = frame_count;
  memcpy(fr, last_frame, fl);
  taskEXIT_CRITICAL(&hs_mux);

  String p = WH("Diagnose");
  p += "<script>setTimeout(()=>location.reload(),5000)</script>";
  p += "<div class='card'><h2>Letzte Antwort der Heizung</h2><p class='sub'>" + String(fc) +
       " Antworten seit dem Neustart, letzte vor " +
       (have_data ? String((millis() - last_rx_ms) / 1000) + " s" : String("–")) +
       ". Aktualisiert alle 5 s. Grün = ausgewertete Bytes.</p>";
  if (!fl) {
    p += "<p>Noch keine Daten empfangen.</p>";
  } else {
    String hex;
    char hb[4];
    for (int i = 0; i < fl; i++) { snprintf(hb, sizeof(hb), "%02X ", fr[i]); hex += hb; }
    p += "<p><code>" + hex + "</code></p><table class='hx'><tr><th>Byte</th><th>Hex</th><th>Dez</th><th>int8</th><th>Bedeutung</th></tr>";
    for (int i = 0; i < fl; i++) {
      const char* m = i == 0x05 ? "Status" : i == 0x09 ? "Leistungsstufe" : i == 0x0B ? "Spannung × 10" :
                      i == 0x0D ? "Ausblastemperatur" : i == 0x0F ? "Raumtemperatur (int8)" : "";
      snprintf(hb, sizeof(hb), "%02X", fr[i]);
      char idx[6];
      snprintf(idx, sizeof(idx), "0x%02X", i);
      p += String("<tr") + (m[0] ? " class='k'" : "") + "><td>" + idx + "</td><td>" + hb + "</td><td>" +
           String(fr[i]) + "</td><td>" + String((int8_t)fr[i]) + "</td><td>" + m + "</td></tr>";
    }
    p += "</table>";
  }
  p += "</div><div class='card'><h2>Ereignisprotokoll</h2><p class='sub'>Neueste zuerst</p>"
       "<pre style='white-space:pre-wrap;font-size:.85em;line-height:1.5'>";
  static char copy[EVLOG_N][EVLOG_LEN];
  taskENTER_CRITICAL(&evlog_mux);
  uint8_t cnt = evlog_count, head = evlog_head;
  memcpy(copy, evlog, sizeof(copy));
  taskEXIT_CRITICAL(&evlog_mux);
  for (int i = 0; i < cnt; i++) {
    p += html_esc(copy[(head + EVLOG_N - 1 - i) % EVLOG_N]);
    p += "\n";
  }
  if (!cnt) p += "(leer)";
  p += "</pre></div>" + WF();
  web_server.send(200, "text/html", p);
}

// ============================================================
//  OTA-Update mit Fortschrittsbalken
// ============================================================
static const char UPD_HTML[] PROGMEM = R"HTML(
<div class='card'>
<p>Firmware-Datei (<code>.bin</code>) auswählen. In der Arduino IDE: <i>Sketch → Kompilierte Binärdatei exportieren</i>.
Während des Updates ist Bluetooth pausiert. Einstellungen bleiben erhalten.</p>
<p class='sub'>Aktuelle Firmware: <b>%FW%</b></p>
<input type='file' id='f' accept='.bin'><br><br>
<button id='ub' onclick='up()'>Update starten</button>
<div class='pbar'><div id='pb'></div></div>
<div class='sub' id='ps'>&nbsp;</div>
</div>
<script>
const $=i=>document.getElementById(i);
function ps(t){$('ps').textContent=t;}
function fail(t){$('pb').className='err';ps(t);$('ub').disabled=false;}
function up(){const f=$('f').files[0];if(!f){ps('Bitte zuerst eine .bin-Datei auswählen');return;}
 if(!f.name.endsWith('.bin')&&!confirm('Die Datei endet nicht auf .bin – trotzdem hochladen?'))return;
 const fd=new FormData();fd.append('f',f,f.name);const x=new XMLHttpRequest();
 $('ub').disabled=true;$('pb').className='';$('pb').style.width='0';
 x.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.round(e.loaded/e.total*100);
  $('pb').style.width=p+'%';$('pb').textContent=p+' %';ps('Übertrage ... '+Math.round(e.loaded/1024)+' / '+Math.round(e.total/1024)+' kB');}};
 x.onload=()=>{if(x.status==200&&x.responseText.indexOf('OK')==0){$('pb').className='ok';$('pb').style.width='100%';
   $('pb').textContent='100 %';ps('Update geschrieben, Gerät startet neu ...');setTimeout(wait,4000);}
  else fail('Fehler: '+x.responseText);};
 x.onerror=()=>fail('Verbindung abgebrochen');
 x.open('POST','/update');x.send(fd);}
function wait(){let n=0;const t=setInterval(async()=>{n++;
 try{const r=await fetch('/api',{cache:'no-store'});const j=await r.json();clearInterval(t);
  ps('Neu gestartet mit Firmware '+j.fw+' – weiter zum Dashboard ...');setTimeout(()=>location.href='/',2000);}
 catch(e){ps('Warte auf Neustart ... '+(n*2+4)+' s');if(n>60){clearInterval(t);fail('Keine Antwort – Seite bitte neu laden');}}},2000);}
</script>
)HTML";

void handle_update_get() {
  String b = FPSTR(UPD_HTML);
  b.replace("%FW%", FW_VERSION);
  web_server.send(200, "text/html", WH("Firmware-Update") + b + WF());
}

void handle_update_post() {
  bool ok = !Update.hasError();
  if (ok) {
    web_server.send(200, "text/plain", "OK");
    log_event("OTA-Update erfolgreich – Neustart");
    stats_save();
    delay(1000);
    ESP.restart();
  } else {
    web_server.send(200, "text/plain", String("FEHLER ") + Update.errorString());
    log_event("OTA-Update fehlgeschlagen: %s", Update.errorString());
    ota_running = false;
  }
}

void handle_update_upload() {
  HTTPUpload& u = web_server.upload();
  esp_task_wdt_reset();                           // Upload laeuft in einem handleClient-Aufruf
  if (u.status == UPLOAD_FILE_START) {
    ota_running = true;
    log_event("OTA-Update gestartet: %s", u.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (Update.write(u.buf, u.currentSize) != u.currentSize) Update.printError(Serial);
  } else if (u.status == UPLOAD_FILE_END) {
    if (!Update.end(true)) Update.printError(Serial);
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    ota_running = false;
    log_event("OTA-Update abgebrochen");
  }
}

// ============================================================
//  setup / loop
// ============================================================
void wdt_setup() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t c = { .timeout_ms = WDT_TIMEOUT_S * 1000, .idle_core_mask = 0, .trigger_panic = true };
  if (esp_task_wdt_reconfigure(&c) != ESP_OK) esp_task_wdt_init(&c);
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Sunster Standheizung BLE -> MQTT Gateway " FW_VERSION " ===");
  log_event("Neustart: %s (FW " FW_VERSION ")", reset_reason_txt());
  wdt_setup();

  config_load();
  memset(&hs, 0, sizeof(hs));
  ble_enabled = cfg.ble_autostart;

  wifi_connect_sta();
  configTzTime(TZ_INFO, NTP_SERVER);

  web_server.on("/",            HTTP_GET,  handle_root);
  web_server.on("/api",         HTTP_GET,  handle_api);
  web_server.on("/api/status",  HTTP_GET,  handle_api);       // Kompatibilitaet zu 1.x
  web_server.on("/api/scan",    HTTP_GET,  handle_api_scan);
  web_server.on("/cmd",         HTTP_POST, handle_cmd);
  web_server.on("/timer",       HTTP_GET,  handle_timer_get);
  web_server.on("/timer",       HTTP_POST, handle_timer_post);
  web_server.on("/fuel",        HTTP_GET,  handle_fuel_get);
  web_server.on("/fuel",        HTTP_POST, handle_fuel_post);
  web_server.on("/config",      HTTP_GET,  handle_config_get);
  web_server.on("/config",      HTTP_POST, handle_config_post);
  web_server.on("/stats_reset", HTTP_POST, handle_stats_reset);
  web_server.on("/dp",          HTTP_GET,  handle_dp_page);
  web_server.on("/update",      HTTP_GET,  handle_update_get);
  web_server.on("/update",      HTTP_POST, handle_update_post, handle_update_upload);
  web_server.begin();

  xTaskCreatePinnedToCore(ble_task, "BLE", 8192, nullptr, 5, nullptr, 1);
}

void loop() {
  esp_task_wdt_reset();
  web_server.handleClient();

  // ── Asynchrone WLAN-Suche abschliessen ──────────────────────
  if (scan_running) {
    int n = WiFi.scanComplete();
    if (n >= 0) {
      scan_store(n);
      WiFi.scanDelete();
      scan_running = false;
      ble_hold_until = 0;
    } else if ((n == WIFI_SCAN_FAILED && millis() - scan_started_ms > 1500) || millis() - scan_started_ms > 20000) {
      scan_running = false;
      ble_hold_until = 0;
    }
  }

  // ── 1x pro Sekunde: Laufzeit, Timer, Heizzeiten ─────────────
  static uint32_t tick_ms = 0;
  if (millis() - tick_ms >= 1000) {
    tick_ms += 1000;
    if (millis() - tick_ms > 5000) tick_ms = millis();
    run_tick();
    sched_loop();
    if (time_ok()) {
      time_t now = time(nullptr);
      struct tm lt;
      localtime_r(&now, &lt);
      static int last_min = -1;
      int key = lt.tm_yday * 1440 + lt.tm_hour * 60 + lt.tm_min;
      if (key != last_min) {
        if (last_min >= 0) sched_minute(lt);    // nicht in der ersten Minute nach dem Start
        last_min = key;
      }
    }
  }

  // ── Statistik sichern, Heap-Waechter, Heizung lange weg ─────
  static uint32_t stats_ms = 0, heap_ms = 0, ble_ok_ms = 0;
  if (stats_dirty && millis() - stats_ms > STATS_SAVE_MS) { stats_ms = millis(); stats_save(); }
  if (millis() - heap_ms > 60000) {
    heap_ms = millis();
    if (ESP.getFreeHeap() < HEAP_MIN_BYTES) {
      log_event("Speicher knapp (%u B) – Neustart", ESP.getFreeHeap());
      stats_save();
      delay(300);
      ESP.restart();
    }
  }
  if (data_valid() || !ble_enabled || !mac_valid() || ota_running) ble_ok_ms = millis();
  if (millis() - ble_ok_ms > BLE_LOST_REBOOT_MS) {
    log_event("Heizung 2 h nicht erreichbar – Neustart");
    stats_save();
    delay(300);
    ESP.restart();
  }

  // ── WLAN-Watchdog (alle 60 s, im AP-Modus alle 5 min) ───────
  static uint32_t wifi_wd_ms = 0;
  uint32_t wd_iv = ap_mode ? 300000 : 60000;
  if (millis() - wifi_wd_ms >= wd_iv) {
    wifi_wd_ms = millis();
    bool has_target = cfg.ssid[0] || FIXED_SSID[0] || FIXED_SSID2[0];
    if (ap_mode ? (has_target && WiFi.softAPgetStationNum() == 0 && !ota_running)
                : WiFi.status() != WL_CONNECTED) {
      log_event("WLAN weg – neuer Verbindungsversuch");
      if (wifi_try_all()) wifi_connected_setup();
      else if (ap_mode) wifi_start_ap();
    }
  }

  if (ap_mode || WiFi.status() != WL_CONNECTED) { delay(5); return; }

  if (!mqtt.connected()) {
    if (cfg.mqtt_host[0] && millis() - last_reconnect_ms > 5000) {
      last_reconnect_ms = millis();
      mqtt_connect();
    }
    delay(5);
    return;
  }
  mqtt.loop();
  if (!ha_done) {
    ha_done = true;
    if (cfg.ha_discovery) publish_ha_discovery();
  }

  // ── Publizieren bei Aenderung (max. alle 2 s) oder Heartbeat ─
  static HeaterState lp;
  static bool     lp_valid = false, lp_ble = false, lp_on = false, lp_ht = false, lp_blen = true;
  static uint32_t lp_rm = 0, lp_tmax = 0;
  static int32_t  lp_tl = -2;
  static String   lp_nx;
  static int32_t  lp_fuel = -1, lp_tank = -1, lp_kw = -1;
  static uint32_t last_pub_ms = 0, heartbeat_ms = 0;
  HeaterState h;
  hs_snapshot(h);
  bool valid = data_valid();
  uint32_t rm = run_on ? run_secs / 60 : 0;
  String nx = sched_text();
  int32_t q_fuel = (int32_t)(fuel_today_l * 100);           // 0,01 l
  int32_t q_tank = tank_known() ? (int32_t)(tank_l * 10) : -1; // 0,1 l
  int32_t q_kw   = (int32_t)(heat_kw(cur_lph()) * 10);       // 0,1 kW
  bool changed = q_fuel != lp_fuel || q_tank != lp_tank || q_kw != lp_kw ||
                 valid != lp_valid || (bool)ble_connected != lp_ble || run_on != lp_on ||
                 cfg.sched_enabled != lp_ht || (bool)ble_enabled != lp_blen || rm != lp_rm ||
                 cfg.max_run_min != lp_tmax || timer_left_min != lp_tl || nx != lp_nx;
  if (!changed && valid) {
    changed = h.status != lp.status || h.level != lp.level || h.exhaust != lp.exhaust ||
              h.room != lp.room || fabsf(h.voltage - lp.voltage) >= 0.2f;
  }
  bool heartbeat = heartbeat_ms == 0 || millis() - heartbeat_ms >= (uint32_t)cfg.publish_interval * 1000UL;
  if ((changed && millis() - last_pub_ms >= 2000) || heartbeat) {
    publish_all();
    lp = h; lp_valid = valid; lp_ble = ble_connected; lp_on = run_on; lp_ht = cfg.sched_enabled;
    lp_blen = ble_enabled; lp_rm = rm; lp_tmax = cfg.max_run_min; lp_tl = timer_left_min; lp_nx = nx;
    lp_fuel = q_fuel; lp_tank = q_tank; lp_kw = q_kw;
    last_pub_ms = millis();
    if (heartbeat) heartbeat_ms = millis();
  }
  delay(5);
}
