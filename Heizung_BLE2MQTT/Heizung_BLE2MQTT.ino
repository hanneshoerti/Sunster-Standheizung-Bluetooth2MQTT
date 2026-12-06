/*
 * Sunster China-Standheizung  ->  BLE  ->  ESP32  ->  WLAN / MQTT / Web-Dashboard
 * ===============================================================================
 * Hardware:  AZDelivery ESP32 D1 Mini NodeMCU (ESP32-WROOM-32), jeder ESP32 geht
 *
 * Arduino IDE:
 *   Board:            "ESP32 Dev Module" (oder "WEMOS D1 MINI ESP32")
 *   Partition Scheme: "Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)"
 *                     (BLE + WLAN + Webserver + OTA passen sonst nicht)
 *   Bibliotheken:     NimBLE-Arduino (h2zero, Library-Manager)
 *                     PubSubClient   (Nick O'Leary)
 *                     Rest ist im ESP32 Core enthalten
 *
 * Erster Start: ESP macht ein WLAN "Dieselheizung" auf (kein Passwort),
 *               dort http://192.168.4.1/config aufrufen und alles eintragen.
 *
 * MQTT (Praefix = "Dieselheizung", aenderbar):
 *   Lesen:     Dieselheizung/status (0 Aus, 1 Zündung, 2 Einschalten, 3 Heizbetrieb, 4 Ausschalten)
 *              Dieselheizung/status_text (dasselbe als Klartext)
 *              Dieselheizung/leistung | spannung | ausblastemp | raumtemp | ble
 *              Dieselheizung/system/uptime | ip | rssi      Dieselheizung/online
 *   Schreiben: Dieselheizung/set/power  (true/false, on/off, 1/0, ein/aus)
 *              Dieselheizung/set/level  (0-10)
 *              Beide Topics zeigen zugleich den Istwert (true = Zuendung/Einschalten/Heizbetrieb),
 *              damit sie im ioBroker als Datenpunkt existieren und beschreibbar sind.
 *              Dieselheizung/set/refresh (beliebiger Wert -> sofort Status abfragen)
 *
 * Protokoll aus den Python-Skripten uebernommen:
 *   Service FFE0 / Characteristic FFE1, Notification-basiert.
 *
 * Changelog:
 *   1.0.1  FIX: Raumtemperatur bei Minusgraden (vorzeichenbehaftetes Byte),
 *          Ausblastemperatur bleibt vorzeichenlos 0..255 Grad
 *   1.0.0  Erste Version: BLE, MQTT (ioBroker), Web-Dashboard, Config mit
 *          WLAN-Suche, OTA, Status-Klartext, Schalten per MQTT
 */

#define FW_VERSION "1.0.1"

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <NimBLEDevice.h>

// ============================================================
//  Konfiguration / Defaults
// ============================================================
#define DEFAULT_HOSTNAME          "Dieselheizung"
#define DEFAULT_MQTT_PORT         1883
#define DEFAULT_MQTT_TOPIC        "Dieselheizung"
#define DEFAULT_HEATER_MAC        "22:0D:10:28:EC:65"
#define DEFAULT_POLL_INTERVAL     10     // Sekunden, Statusabfrage per BLE
#define DEFAULT_PUBLISH_INTERVAL  60     // Sekunden, Heartbeat fuer MQTT
#define DATA_STALE_MS             35000  // so lange gilt ein Status als gueltig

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
HeaterState  hs;
HeaterState  last_published;

WiFiClient   wifi_client;
PubSubClient mqtt(wifi_client);
WebServer    web_server(80);

NimBLEClient*               ble_client = nullptr;
NimBLERemoteCharacteristic* ble_char   = nullptr;

volatile bool     ble_connected   = false;
volatile uint32_t last_rx_ms      = 0;
volatile bool     have_data       = false;
volatile int8_t   pending_power   = -1;   // -1 nichts, 0 aus, 1 ein
volatile int8_t   pending_level   = -1;   // -1 nichts, 0..10
volatile bool     pending_refresh = false;
volatile uint32_t ble_hold_until  = 0;    // BLE pausieren (z.B. waehrend WLAN-Suche)
volatile bool     ble_connecting  = false; // gerade Verbindungsaufbau zur Heizung
volatile uint32_t pending_cmd_ms  = 0;     // Zeitpunkt des letzten Schaltbefehls
uint32_t          mirror_ms       = 0;     // letzter Spiegelwert (set/power, set/level)
uint32_t          mqtt_sub_ms     = 0;     // Zeitpunkt des letzten MQTT-Subscribe

bool     ap_mode           = false;
bool     last_pub_valid    = false;
bool     last_pub_ble      = false;
uint32_t last_reconnect_ms = 0;
uint32_t last_heartbeat_ms = 0;

// ============================================================
//  Konfiguration laden / speichern
// ============================================================
void config_load() {
  memset(&cfg, 0, sizeof(cfg));
  strlcpy(cfg.hostname,   DEFAULT_HOSTNAME,   sizeof(cfg.hostname));
  strlcpy(cfg.mqtt_topic, DEFAULT_MQTT_TOPIC, sizeof(cfg.mqtt_topic));
  strlcpy(cfg.heater_mac, DEFAULT_HEATER_MAC, sizeof(cfg.heater_mac));
  cfg.mqtt_port        = DEFAULT_MQTT_PORT;
  cfg.poll_interval    = DEFAULT_POLL_INTERVAL;
  cfg.publish_interval = DEFAULT_PUBLISH_INTERVAL;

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
  prefs.end();

  // Alten Standard-Hostnamen aus frueheren Versionen automatisch ersetzen
  if (strcmp(cfg.hostname, "Heizung_Gateway") == 0)
    strlcpy(cfg.hostname, DEFAULT_HOSTNAME, sizeof(cfg.hostname));

  if (cfg.poll_interval < 3)     cfg.poll_interval = 3;
  if (cfg.publish_interval < 5)  cfg.publish_interval = 5;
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
  prefs.end();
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
  // Layout wie in den Python-Skripten
  if (len < 0x10) return;
  hs.status  = d[0x05];
  hs.level   = d[0x09];
  hs.voltage = d[0x0B] / 10.0f;
  // Ausblastemperatur: vorzeichenlos 0..255 Grad (im Heizbetrieb z.B. 181)
  hs.exhaust = d[0x0D];
  // Raumtemperatur: vorzeichenbehaftet (Zweierkomplement), 255 = -1 Grad, 254 = -2 Grad
  hs.room    = (int8_t)d[0x0F];
  last_rx_ms = millis();
  have_data  = true;
  Serial.printf("[BLE] Status=%u Stufe=%u/10 U=%.1fV Ausblas=%d Raum=%d\n",
                hs.status, hs.level, hs.voltage, hs.exhaust, hs.room);
}

static bool ble_connect() {
  if (ble_client) {
    NimBLEDevice::deleteClient(ble_client);
    ble_client = nullptr;
    ble_char   = nullptr;
  }
  ble_client = NimBLEDevice::createClient();

  Serial.printf("[BLE] Verbinde mit %s ...\n", cfg.heater_mac);
  bool ok = ble_client->connect(NimBLEAddress(cfg.heater_mac, BLE_ADDR_PUBLIC));
  if (!ok) {
    ok = ble_client->connect(NimBLEAddress(cfg.heater_mac, BLE_ADDR_RANDOM));
  }
  if (!ok) {
    Serial.println("[BLE] Verbindung fehlgeschlagen");
    return false;
  }

  NimBLERemoteService* svc = ble_client->getService(NimBLEUUID((uint16_t)0xFFE0));
  if (!svc) {
    Serial.println("[BLE] Service FFE0 nicht gefunden");
    ble_client->disconnect();
    return false;
  }
  ble_char = svc->getCharacteristic(NimBLEUUID((uint16_t)0xFFE1));
  if (!ble_char) {
    Serial.println("[BLE] Characteristic FFE1 nicht gefunden");
    ble_client->disconnect();
    return false;
  }
  if (ble_char->canNotify()) {
    if (!ble_char->subscribe(true, notify_cb)) {
      Serial.println("[BLE] Subscribe fehlgeschlagen");
      ble_client->disconnect();
      return false;
    }
  }
  Serial.println("[BLE] Verbunden, Notifications aktiv");
  return true;
}

void ble_task(void*) {
  NimBLEDevice::init("");
  uint32_t last_try = 0, last_poll = 0, status_after_cmd = 0;
  bool first = true;
  uint8_t buf[20];

  for (;;) {
    // Waehrend einer WLAN-Suche kein BLE-Verbindungsaufbau,
    // sonst stoert die Funk-Koexistenz den WLAN-Scan.
    if (millis() < ble_hold_until) {
      vTaskDelay(300 / portTICK_PERIOD_MS);
      continue;
    }
    if (!ble_client || !ble_client->isConnected()) {
      ble_connected = false;
      if (first || millis() - last_try >= 15000) {
        first = false;
        last_try = millis();
        ble_connecting = true;
        bool conn_ok = ble_connect();
        ble_connecting = false;
        if (conn_ok) {
          ble_connected = true;
          last_poll = 0;   // sofort Status holen
        }
      }
      vTaskDelay(500 / portTICK_PERIOD_MS);
      continue;
    }
    ble_connected = true;

    // Schaltbefehle
    // Befehle, die laenger als 10 s warten (z.B. weil BLE getrennt war), werden
    // verworfen - eine Heizung soll nicht Minuten spaeter ploetzlich schalten.
    bool fresh = (millis() - pending_cmd_ms) < 10000;
    int8_t pp = pending_power;
    if (pp >= 0) {
      pending_power = -1;
      if (!fresh) {
        Serial.println("[BLE] Alter Schaltbefehl verworfen");
      } else {
        if (pp) cmd_on(buf); else cmd_off(buf);
        Serial.printf("[BLE] Sende %s\n", pp ? "EIN" : "AUS");
        ble_write(buf, 20);
        status_after_cmd = millis() + 1500;
      }
    }
    int8_t pl = pending_level;
    if (pl >= 0) {
      pending_level = -1;
      if (!fresh) {
        Serial.println("[BLE] Alter Leistungsbefehl verworfen");
      } else {
        cmd_level(buf, (uint8_t)pl);
        Serial.printf("[BLE] Sende Leistungsstufe %d\n", pl);
        ble_write(buf, 20);
        status_after_cmd = millis() + 1500;
      }
    }

    // Statusabfrage
    bool due = (millis() - last_poll >= (uint32_t)cfg.poll_interval * 1000UL) || last_poll == 0;
    if (pending_refresh || due || (status_after_cmd && millis() >= status_after_cmd)) {
      pending_refresh  = false;
      status_after_cmd = 0;
      last_poll = millis();
      cmd_status(buf);
      if (!ble_write(buf, 20)) Serial.println("[BLE] Status-Write fehlgeschlagen");
    }
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

static bool data_valid() {
  return have_data && (millis() - last_rx_ms) < DATA_STALE_MS;
}

static const char* status_text(uint8_t s) {
  switch (s) {
    case 0: return "Aus";
    case 1: return "Zündung";
    case 2: return "Einschalten";
    case 3: return "Heizbetrieb";
    case 4: return "Ausschalten";
    default: return "Unbekannt";
  }
}

// "an" = Zuendung, Einschalten oder Heizbetrieb
static bool power_is_on() { return hs.status >= 1 && hs.status <= 3; }

// ============================================================
//  MQTT
// ============================================================
String T(const char* suffix) { return String(cfg.mqtt_topic) + "/" + suffix; }

void mqtt_cb(char* topic, byte* payload, unsigned int len) {
  String t = topic;
  String v;
  for (unsigned int i = 0; i < len && i < 16; i++) v += (char)payload[i];
  v.trim(); v.toLowerCase();
  Serial.printf("[MQTT] RX %s = %s\n", topic, v.c_str());

  bool is_power = t.endsWith("/set/power");
  bool is_level = t.endsWith("/set/level");
  if (t.endsWith("/set/refresh")) { pending_refresh = true; return; }
  if (!is_power && !is_level) return;

  // Schutz: set/power und set/level werden vom ESP auch als Istwert veroeffentlicht
  // (damit der Datenpunkt im ioBroker existiert). Das Echo davon und alte Werte
  // direkt nach dem Verbinden duerfen die Heizung nie schalten.
  if (millis() - mqtt_sub_ms < 5000 || millis() - mirror_ms < 1500) {
    Serial.println("[MQTT] Befehl ignoriert (Echo/Startschutz)");
    return;
  }

  if (is_power) {
    int want = -1;
    if (v == "on" || v == "true" || v == "1" || v == "ein")        want = 1;
    else if (v == "off" || v == "false" || v == "0" || v == "aus") want = 0;
    if (want < 0) return;
    if (data_valid() && want == (power_is_on() ? 1 : 0)) {
      Serial.println("[MQTT] Heizung ist schon im gewuenschten Zustand");
      return;
    }
    pending_cmd_ms = millis();
    pending_power  = want;
  } else {
    int l = v.toInt();
    if (l < 0 || l > 10) return;
    if (data_valid() && l == hs.level) return;
    pending_cmd_ms = millis();
    pending_level  = l;
  }
}

bool mqtt_connect() {
  if (!cfg.mqtt_host[0]) return false;
  mqtt.setServer(cfg.mqtt_host, cfg.mqtt_port);
  mqtt.setBufferSize(512);
  mqtt.setCallback(mqtt_cb);
  String lwt = T("online");
  bool ok = cfg.mqtt_user[0]
    ? mqtt.connect(cfg.hostname, cfg.mqtt_user, cfg.mqtt_pass, lwt.c_str(), 0, true, "false")
    : mqtt.connect(cfg.hostname, nullptr, nullptr, lwt.c_str(), 0, true, "false");
  if (ok) {
    mqtt.publish(lwt.c_str(), "true", true);
    mqtt.subscribe(T("set/#").c_str());
    mqtt_sub_ms = millis();
    last_pub_valid = false;       // alles neu publizieren
    last_heartbeat_ms = 0;
    Serial.println("[MQTT] Verbunden");
  } else {
    Serial.printf("[MQTT] Fehler: %d\n", mqtt.state());
  }
  return ok;
}

void publish_all() {
  char b[24];
  mqtt.publish(T("ble").c_str(), ble_connected ? "true" : "false", true);
  if (data_valid()) {
    snprintf(b, sizeof(b), "%u", hs.status);   mqtt.publish(T("status").c_str(), b, true);
    mqtt.publish(T("status_text").c_str(), status_text(hs.status), true);
    snprintf(b, sizeof(b), "%u", hs.level);    mqtt.publish(T("leistung").c_str(), b, true);
    snprintf(b, sizeof(b), "%.1f", hs.voltage);mqtt.publish(T("spannung").c_str(), b, true);
    snprintf(b, sizeof(b), "%d", hs.exhaust);  mqtt.publish(T("ausblastemp").c_str(), b, true);
    snprintf(b, sizeof(b), "%d", hs.room);     mqtt.publish(T("raumtemp").c_str(), b, true);
    // Istwerte auf den Schalt-Topics, damit die Datenpunkte im ioBroker existieren
    // und den echten Zustand zeigen (nicht retained, siehe Echo-Schutz in mqtt_cb)
    mqtt.publish(T("set/power").c_str(), power_is_on() ? "true" : "false");
    snprintf(b, sizeof(b), "%u", hs.level);    mqtt.publish(T("set/level").c_str(), b);
    mirror_ms = millis();
  }
  snprintf(b, sizeof(b), "%lu", millis() / 1000);
  mqtt.publish(T("system/uptime").c_str(), b);
  mqtt.publish(T("system/ip").c_str(), WiFi.localIP().toString().c_str());
  snprintf(b, sizeof(b), "%d", WiFi.RSSI());
  mqtt.publish(T("system/rssi").c_str(), b);
  Serial.println("[MQTT] Daten publiziert");
}

// ============================================================
//  WiFi
// ============================================================
// --- WLAN-Suchergebnisse (Cache) ---
struct ScanEntry { char ssid[33]; int rssi; bool open; };
ScanEntry         scan_list[20];
int               scan_count      = 0;
volatile bool     scan_running    = false;
uint32_t          scan_started_ms = 0;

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
  for (int i = 0; i < scan_count - 1; i++)          // nach Signal sortieren
    for (int j = 0; j < scan_count - 1 - i; j++)
      if (scan_list[j].rssi < scan_list[j + 1].rssi) {
        ScanEntry t = scan_list[j]; scan_list[j] = scan_list[j + 1]; scan_list[j + 1] = t;
      }
}

String scan_options_html() {
  String h = "<option value=''>-- ";
  h += scan_count ? String(scan_count) + " Netzwerke (Stand Start)" : String("keine Liste - Neu suchen klicken");
  h += " --</option>";
  for (int i = 0; i < scan_count; i++) {
    String s = scan_list[i].ssid;
    s.replace("&", "&amp;"); s.replace("<", "&lt;"); s.replace(">", "&gt;");
    s.replace("\"", "&quot;"); s.replace("'", "&#39;");
    h += "<option value=\"" + s + "\">" + s + "  (" + String(scan_list[i].rssi) + " dBm" +
         (scan_list[i].open ? ", offen" : "") + ")</option>";
  }
  return h;
}

void wifi_start_ap() {
  ap_mode = true;
  // Einmal VOR dem Aufmachen des AP scannen: sonst wuerde das Handy beim Suchen
  // die Verbindung verlieren. Die Liste bleibt im Speicher und wird auf der
  // Config-Seite sofort angezeigt.
  WiFi.disconnect();
  WiFi.mode(WIFI_STA);
  delay(200);
  int n = WiFi.scanNetworks(false, true);
  Serial.printf("[WiFi] Start-Scan: %d Netzwerke\n", n);
  if (n > 0) scan_store(n);
  WiFi.scanDelete();
  WiFi.mode(WIFI_AP_STA);
  const char* ssid = "Dieselheizung";
  WiFi.softAP(ssid);
  Serial.printf("[WiFi] AP: %s  IP: %s\n", ssid, WiFi.softAPIP().toString().c_str());
}

void wifi_connect_sta() {
  if (!cfg.ssid[0]) { wifi_start_ap(); return; }
  WiFi.setHostname(cfg.hostname);   // muss VOR WiFi.mode/begin gesetzt werden
  WiFi.mode(WIFI_STA);
  WiFi.begin(cfg.ssid, cfg.wifi_pass);
  Serial.printf("[WiFi] Verbinde mit '%s'", cfg.ssid);
  uint32_t t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) { delay(500); Serial.print("."); }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    ap_mode = false;
    Serial.printf("[WiFi] IP: %s\n", WiFi.localIP().toString().c_str());
    MDNS.begin(cfg.hostname);
  } else {
    Serial.println("[WiFi] Fehlgeschlagen -> AP");
    wifi_start_ap();
  }
}

// ============================================================
//  Web-Interface
// ============================================================
String WH(const char* title) {
  return String("<!DOCTYPE html><html><head><meta charset='UTF-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Heizung</title><style>"
    "body{font-family:sans-serif;margin:0;background:#1a1a2e;color:#e0e0e0}"
    ".w{max-width:900px;margin:0 auto;padding:20px}"
    "h1{color:#0f9}h2{color:#0cf;border-bottom:1px solid #444;padding-bottom:4px}"
    "nav{background:#16213e;padding:10px 20px;display:flex;gap:12px;flex-wrap:wrap;align-items:center}"
    "nav a{color:#0cf;text-decoration:none;padding:5px 12px;border-radius:5px}"
    "nav a:hover{background:#0cf;color:#000}"
    "table{width:100%;border-collapse:collapse;margin:8px 0}"
    "td,th{padding:7px 11px;border:1px solid #333;text-align:left}"
    "th{background:#16213e;color:#0cf}tr:hover{background:#1e2a4a}"
    "input,select{background:#16213e;color:#e0e0e0;border:1px solid #444;"
    "padding:6px 10px;border-radius:4px;width:100%;box-sizing:border-box}"
    "input[type=submit],button{background:#0cf;color:#000;border:none;"
    "padding:10px 20px;border-radius:5px;cursor:pointer;font-weight:bold;width:auto}"
    "button.off{background:#f55;color:#fff}button.on{background:#0f9}"
    "input[type=range]{padding:0}"
    ".card{background:#16213e;border-radius:8px;padding:15px;margin:10px 0}"
    ".row{display:flex;gap:10px;align-items:center;margin:7px 0}"
    ".row label{min-width:190px;color:#aaa}"
    ".on{background:#0f9;color:#000}.off{background:#f55;color:#fff}"
    ".badge{display:inline-block;padding:2px 8px;border-radius:10px;font-size:.85em}"
    ".big{font-size:2em;font-weight:bold;color:#0f9}"
    ".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px}"
    ".grid div{background:#1e2a4a;border-radius:8px;padding:12px;text-align:center}"
    ".grid span{display:block;color:#aaa;font-size:.85em}"
    "</style></head><body>"
    "<nav><strong style='color:#0f9;padding:5px 12px 5px 0;line-height:normal'>Heizung Gateway</strong>"
    "<a href='/'>Status</a><a href='/config'>Config</a><a href='/update'>Update</a></nav>"
    "<div class='w'><h1>") + title + "</h1>";
}
String WF() { return "</div></body></html>"; }

static const char DASH_BODY[] PROGMEM = R"rawliteral(
<div class='card'><h2>Heizung</h2>
<div class='grid'>
<div><span>Status</span><b class='big' id='st' style='font-size:1.4em'>-</b></div>
<div><span>Leistungsstufe</span><b class='big' id='lv'>-</b></div>
<div><span>Raumtemperatur</span><b class='big' id='rt'>-</b></div>
<div><span>Ausblastemperatur</span><b class='big' id='ab'>-</b></div>
<div><span>Spannung</span><b class='big' id='sp'>-</b></div>
</div>
<p>BLE: <span class='badge off' id='ble'>getrennt</span>
 &nbsp; Daten: <span class='badge off' id='dat'>keine</span>
 &nbsp; MQTT: <span class='badge off' id='mq'>getrennt</span></p></div>
<div class='card'><h2>Steuerung</h2>
<p><button class='on' onclick="cmd('on')">Einschalten</button>
 <button class='off' onclick="cmd('off')">Ausschalten</button>
 <button onclick="cmd('refresh')">Status abfragen</button></p>
<div class='row'><label>Leistungsstufe: <b id='lvv'>5</b></label>
<input type='range' id='lvl' min='0' max='10' value='5' oninput="document.getElementById('lvv').innerText=this.value">
<button onclick="cmd('level',document.getElementById('lvl').value)">Setzen</button></div></div>
<div class='card'><h2>System</h2><table>
<tr><td>Hostname</td><td id='hn'>-</td></tr>
<tr><td>Firmware</td><td>)rawliteral" FW_VERSION R"rawliteral(</td></tr>
<tr><td>IP</td><td id='ip'>-</td></tr>
<tr><td>RSSI</td><td id='rs'>-</td></tr>
<tr><td>Uptime</td><td id='up'>-</td></tr>
<tr><td>Letzte Antwort</td><td id='ag'>-</td></tr></table></div>
<script>
function badge(id,ok,t1,t0){var e=document.getElementById(id);e.className='badge '+(ok?'on':'off');e.innerText=ok?t1:t0;}
function set(id,v){document.getElementById(id).innerText=v;}
async function upd(){try{
 var j=await (await fetch('/api/status')).json();
 set('st',j.valid?j.status_text:'-');set('lv',j.valid?j.level+'/10':'-');
 set('rt',j.valid?j.room+' °C':'-');set('ab',j.valid?j.exhaust+' °C':'-');
 set('sp',j.valid?j.voltage.toFixed(1)+' V':'-');
 badge('ble',j.ble,'verbunden','getrennt');badge('dat',j.valid,'aktuell','keine');
 badge('mq',j.mqtt,'verbunden','getrennt');
 set('hn',j.host);set('ip',j.ip);set('rs',j.rssi+' dBm');set('up',j.uptime+' s');
 set('ag',j.age>=0?j.age+' s':'-');
}catch(e){}}
async function cmd(c,v){var b='c='+c+(v!==undefined?'&v='+v:'');
 await fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b});
 setTimeout(upd,2500);}
upd();setInterval(upd,3000);
</script>
)rawliteral";

void handle_root() {
  String p = WH("Standheizung");
  p += FPSTR(DASH_BODY);
  p += WF();
  web_server.send(200, "text/html", p);
}

void handle_api_status() {
  bool valid = data_valid();
  int age = have_data ? (int)((millis() - last_rx_ms) / 1000) : -1;
  String ip = ap_mode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  char b[480];
  snprintf(b, sizeof(b),
    "{\"ble\":%s,\"valid\":%s,\"mqtt\":%s,\"status\":%u,\"status_text\":\"%s\",\"level\":%u,\"voltage\":%.1f,"
    "\"exhaust\":%d,\"room\":%d,\"age\":%d,\"host\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,\"uptime\":%lu}",
    ble_connected ? "true" : "false", valid ? "true" : "false",
    mqtt.connected() ? "true" : "false",
    hs.status, status_text(hs.status), hs.level, hs.voltage, hs.exhaust, hs.room, age,
    cfg.hostname, ip.c_str(), ap_mode ? 0 : WiFi.RSSI(), millis() / 1000);
  web_server.send(200, "application/json", b);
}

// WLAN-Suche: Ergebnisse kommen aus dem Cache. "?start=1" startet eine neue
// (asynchrone) Suche. Dabei wechselt der ESP die Kanaele, der AP kann kurz
// wegbrechen - die Seite fragt danach erneut ab.
void handle_api_scan() {
  if (web_server.hasArg("start")) {
    if (!scan_running) {
      ble_hold_until = millis() + 25000;   // BLE waehrend der Suche pausieren
      for (uint32_t t0 = millis(); ble_connecting && millis() - t0 < 12000; ) delay(100);
      web_server.send(200, "application/json", "{\"started\":true}");
      delay(150);                          // Antwort noch rausschicken
      scan_running    = true;
      scan_started_ms = millis();
      WiFi.scanNetworks(true, true, false, 120);   // asynchron, kurze Kanalzeit
    } else {
      web_server.send(200, "application/json", "{\"started\":false}");
    }
    return;
  }
  String j = String("{\"running\":") + (scan_running ? "true" : "false") + ",\"nets\":[";
  for (int i = 0; i < scan_count; i++) {
    String s = scan_list[i].ssid;
    s.replace("\\", "\\\\");
    s.replace("\"", "\\\"");
    if (i) j += ",";
    j += "{\"ssid\":\"" + s + "\",\"rssi\":" + String(scan_list[i].rssi) +
         ",\"open\":" + (scan_list[i].open ? "true" : "false") + "}";
  }
  j += "]}";
  web_server.send(200, "application/json", j);
}

void handle_cmd() {
  String c = web_server.arg("c");
  pending_cmd_ms = millis();
  if (c == "on")           pending_power = 1;
  else if (c == "off")     pending_power = 0;
  else if (c == "refresh") pending_refresh = true;
  else if (c == "level") {
    int l = web_server.arg("v").toInt();
    if (l >= 0 && l <= 10) pending_level = l;
  } else {
    web_server.send(400, "application/json", "{\"ok\":false}");
    return;
  }
  web_server.send(200, "application/json", "{\"ok\":true}");
}

void handle_config_get() {
  String p = WH("Konfiguration");
  p += "<form method='POST' action='/config'>"
       "<div class='card'><h2>WiFi</h2>"
       "<div class='row'><label>SSID</label><input id='ssid' name='ssid' value='" + String(cfg.ssid) + "'></div>"
       "<div class='row'><label>Netzwerke</label>"
       "<button type='button' id='scanbtn' onclick='scan()'>Neu suchen</button>"
       "<select id='nets' onchange=\"if(this.value)document.getElementById('ssid').value=this.value\">" + scan_options_html() + "</select></div>"
       "<div class='row'><label>Passwort</label><input name='wp' type='password' placeholder='(unveraendert)'></div>"
       "<script>"
       "function ft(u){var c=new AbortController();setTimeout(function(){c.abort()},3000);return fetch(u,{signal:c.signal});}"
       "function sleep(ms){return new Promise(function(r){setTimeout(r,ms)});}"
       "function render(j){var s=document.getElementById('nets');s.options.length=0;"
       "s.add(new Option('-- '+j.nets.length+' Netzwerke --',''));"
       "j.nets.forEach(function(n){s.add(new Option(n.ssid+'  ('+n.rssi+' dBm'+(n.open?', offen':'')+')',n.ssid));});}"
       "async function scan(){"
       "var b=document.getElementById('scanbtn'),s=document.getElementById('nets');"
       "b.disabled=true;b.innerText='Suche...';s.options.length=0;"
       "s.add(new Option('-- Suche laeuft, Verbindung kann kurz abbrechen --',''));"
       "try{await ft('/api/scan?start=1');}catch(e){}"
       "for(var i=0;i<20;i++){await sleep(2000);"
       "try{var j=await (await ft('/api/scan')).json();if(!j.running){render(j);break;}}catch(e){}}"
       "b.disabled=false;b.innerText='Neu suchen';}"
       "</script>"
       "</div><div class='card'><h2>MQTT (ioBroker)</h2>"
       "<div class='row'><label>Broker</label><input name='mh' value='" + String(cfg.mqtt_host) + "'></div>"
       "<div class='row'><label>Port</label><input name='mp' value='" + String(cfg.mqtt_port) + "'></div>"
       "<div class='row'><label>User</label><input name='mu' value='" + String(cfg.mqtt_user) + "'></div>"
       "<div class='row'><label>Passwort</label><input name='mpw' type='password' placeholder='(unveraendert)'></div>"
       "<div class='row'><label>Topic-Praefix</label><input name='mt' value='" + String(cfg.mqtt_topic) + "'></div>"
       "<div class='row'><label>Heartbeat (s)</label><input name='pi' value='" + String(cfg.publish_interval) + "'></div>"
       "</div><div class='card'><h2>Heizung / Geraet</h2>"
       "<div class='row'><label>Heizung BLE-MAC</label><input name='mac' value='" + String(cfg.heater_mac) + "'></div>"
       "<div class='row'><label>Statusabfrage (s)</label><input name='po' value='" + String(cfg.poll_interval) + "'></div>"
       "<div class='row'><label>Hostname</label><input name='hn' value='" + String(cfg.hostname) + "'></div>"
       "</div><input type='submit' value='Speichern und Neustart'></form>" + WF();
  web_server.send(200, "text/html", p);
}

void handle_config_post() {
  if (web_server.hasArg("ssid")) { String s = web_server.arg("ssid"); s.trim(); strlcpy(cfg.ssid, s.c_str(), sizeof(cfg.ssid)); }
  if (web_server.hasArg("mh"))  { String s = web_server.arg("mh");  s.trim(); strlcpy(cfg.mqtt_host, s.c_str(), sizeof(cfg.mqtt_host)); }
  if (web_server.hasArg("mu"))  strlcpy(cfg.mqtt_user,  web_server.arg("mu").c_str(), sizeof(cfg.mqtt_user));
  if (web_server.hasArg("mt"))  strlcpy(cfg.mqtt_topic, web_server.arg("mt").c_str(), sizeof(cfg.mqtt_topic));
  if (web_server.hasArg("hn"))  strlcpy(cfg.hostname,   web_server.arg("hn").c_str(), sizeof(cfg.hostname));
  if (web_server.hasArg("mac")) { String s = web_server.arg("mac"); s.trim(); strlcpy(cfg.heater_mac, s.c_str(), sizeof(cfg.heater_mac)); }
  String w = web_server.arg("wp");  if (w.length()) strlcpy(cfg.wifi_pass, w.c_str(), sizeof(cfg.wifi_pass));
  String m = web_server.arg("mpw"); if (m.length()) strlcpy(cfg.mqtt_pass, m.c_str(), sizeof(cfg.mqtt_pass));
  if (web_server.hasArg("mp")) cfg.mqtt_port        = web_server.arg("mp").toInt();
  if (web_server.hasArg("pi")) cfg.publish_interval = web_server.arg("pi").toInt();
  if (web_server.hasArg("po")) cfg.poll_interval    = web_server.arg("po").toInt();
  config_save();
  web_server.send(200, "text/html", WH("OK") +
    "<div class='card'>Gespeichert. Neustart...</div>"
    "<script>setTimeout(()=>location.href='/',5000)</script>" + WF());
  delay(2000);
  ESP.restart();
}

void handle_update_get() {
  web_server.send(200, "text/html", WH("Firmware Update") +
    "<div class='card'><p>.bin Datei hochladen</p>"
    "<form method='POST' action='/update' enctype='multipart/form-data'>"
    "<div class='row'><input type='file' name='f' accept='.bin'></div><br>"
    "<input type='submit' value='Update'></form></div>" + WF());
}
void handle_update_post() {
  bool ok = !Update.hasError();
  web_server.send(200, "text/html", WH("Update") +
    "<div class='card'>" + (ok ? "OK! Neustart..." : "Fehler!") + "</div>" +
    (ok ? "<script>setTimeout(()=>location.href='/',8000)</script>" : "") + WF());
  if (ok) { delay(1000); ESP.restart(); }
}
void handle_update_upload() {
  HTTPUpload& u = web_server.upload();
  if (u.status == UPLOAD_FILE_START)      { if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial); }
  else if (u.status == UPLOAD_FILE_WRITE) { if (Update.write(u.buf, u.currentSize) != u.currentSize) Update.printError(Serial); }
  else if (u.status == UPLOAD_FILE_END)   { if (!Update.end(true)) Update.printError(Serial); }
}

// ============================================================
//  setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Heizung BLE -> MQTT Gateway ===");

  config_load();
  memset(&hs, 0, sizeof(hs));
  memset(&last_published, 0, sizeof(last_published));

  wifi_connect_sta();

  web_server.on("/",           HTTP_GET,  handle_root);
  web_server.on("/api/status", HTTP_GET,  handle_api_status);
  web_server.on("/api/scan",   HTTP_GET,  handle_api_scan);
  web_server.on("/cmd",        HTTP_POST, handle_cmd);
  web_server.on("/config",     HTTP_GET,  handle_config_get);
  web_server.on("/config",     HTTP_POST, handle_config_post);
  web_server.on("/update",     HTTP_GET,  handle_update_get);
  web_server.on("/update",     HTTP_POST, handle_update_post, handle_update_upload);
  web_server.begin();
  Serial.println("[Web] Server gestartet");

  xTaskCreatePinnedToCore(ble_task, "BLE", 8192, nullptr, 5, nullptr, 1);
}

void loop() {
  web_server.handleClient();

  // Asynchrone WLAN-Suche abschliessen
  if (scan_running) {
    int n = WiFi.scanComplete();
    if (n >= 0) {
      scan_store(n);
      WiFi.scanDelete();
      scan_running  = false;
      ble_hold_until = 0;
    } else if ((n == WIFI_SCAN_FAILED && millis() - scan_started_ms > 1500) ||
               millis() - scan_started_ms > 20000) {
      scan_running  = false;
      ble_hold_until = 0;
    }
  }

  // ── WiFi Watchdog ───────────────────────────────────────────
  static uint32_t wd_ms = 0;
  if (millis() - wd_ms >= 60000) {
    wd_ms = millis();
    if (!ap_mode && cfg.ssid[0] && WiFi.status() != WL_CONNECTED) {
      Serial.println("[WiFi] Verbindung weg - Reconnect...");
      WiFi.disconnect();
      delay(300);
      WiFi.begin(cfg.ssid, cfg.wifi_pass);
    }
    // AP-Modus trotz gespeicherter SSID (z.B. Router war beim Start noch nicht da):
    // nach 5 Minuten neu starten, sofern gerade niemand am AP konfiguriert.
    if (ap_mode && cfg.ssid[0] && millis() > 300000 && WiFi.softAPgetStationNum() == 0) {
      Serial.println("[WiFi] AP-Modus, SSID gesetzt -> Neustart");
      ESP.restart();
    }
  }

  if (ap_mode) { delay(10); return; }
  if (WiFi.status() != WL_CONNECTED) { delay(10); return; }

  if (!mqtt.connected()) {
    if (cfg.mqtt_host[0] && millis() - last_reconnect_ms > 5000) {
      last_reconnect_ms = millis();
      mqtt_connect();
    }
    delay(10);
    return;
  }

  mqtt.loop();

  // Publish bei Aenderung oder Heartbeat
  bool valid   = data_valid();
  bool changed = (valid != last_pub_valid) || ((bool)ble_connected != last_pub_ble);
  if (!changed && valid) {
    changed = hs.status != last_published.status || hs.level != last_published.level ||
              hs.exhaust != last_published.exhaust || hs.room != last_published.room ||
              fabsf(hs.voltage - last_published.voltage) >= 0.2f;
  }
  bool heartbeat = (millis() - last_heartbeat_ms) >= (uint32_t)cfg.publish_interval * 1000UL;
  if (changed || heartbeat) {
    publish_all();
    last_published    = hs;
    last_pub_valid    = valid;
    last_pub_ble      = ble_connected;
    last_heartbeat_ms = millis();
  }
  delay(10);
}
