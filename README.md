# Sunster Standheizung Bluetooth → MQTT Gateway

ESP32-Gateway für **Sunster China-Standheizungen** (Diesel), die sonst nur per Handy-App über Bluetooth (BLE) steuerbar sind.
Der ESP32 hält die BLE-Verbindung zur Heizung, bietet ein **Live-Dashboard** mit **Heizzeiten** und bindet die Heizung per **MQTT** an ioBroker, Home Assistant oder jedes andere Smarthome-System an. Ohne Cloud, ohne Handy-App.

![Dashboard (Beispieldaten)](docs/dashboard.png)

```
Heizung  <--BLE-->  ESP32  <--WLAN-->  MQTT-Broker / ioBroker / Home Assistant
                      |
                      +--> Web-Dashboard, Heizzeiten, Konfiguration, OTA-Update, Diagnose
```

> Das Protokoll stammt aus eigenem Mitschnitt der App-Kommunikation (Service `FFE0`, Characteristic `FFE1`).
> Getestet mit einer Sunster-Heizung; andere Modelle können abweichen. Inoffizielles Projekt, Nutzung auf eigene Gefahr – es wird ein Gerät mit Brennstoff und offener Flamme geschaltet.

## Funktionen

- **Live-Dashboard** (Update alle 2 s): Gauges für Raumtemperatur, Ausblastemperatur und Leistungsstufe, Kacheln für Spannung, Laufzeit, Betriebsstunden, Laufzeit-Timer und nächste Heizzeit
- **Steuerung:** Ein/Aus-Schalter, Leistungsstufe 1–10 per Tipp, Status abfragen
- **Heizzeiten:** 8 Wochenprogramme mit Wochentagen, Startzeit, Dauer und optionaler Leistungsstufe. Global ein-/ausschaltbar (Web und MQTT)
- **Laufzeit-Timer:** schaltet die Heizung nach einer einstellbaren Höchstlaufzeit ab (Aus, 30 min … 8 h), mit „+30 min“-Verlängerung
- **Statistik:** Laufzeit des aktuellen Laufs, Betriebsstunden und Anzahl Starts (im Flash gespeichert)
- **Verbrauch und Heizleistung** (geschätzt): kW und l/h live, Diesel und Wärme heute/gesamt
- **Tanküberwachung:** Füllstand, Restlaufzeit, Warnung bei niedrigem Stand, Kalibrierung beim Tanken
- **OTA-Update** mit Fortschrittsbalken und automatischem Neuladen nach dem Neustart
- **Diagnose-Seite:** Rohdaten der letzten Antwort Byte für Byte plus Ereignisprotokoll (wer hat wann was geschaltet)
- **MQTT** mit ioBroker-tauglichen Topics, optional **Home-Assistant-Discovery**
- **Dauerbetrieb:** Hardware-Watchdog, automatische Wiederverbindung für BLE, WLAN und MQTT, Neustart bei hängender Verbindung oder knappem Speicher, zwei Fallback-WLANs, Setup-WLAN
- **„BLE trennen“** für die Handy-App, nach 30 min verbindet sich das Gateway automatisch wieder

## Hardware

- Beliebiger **ESP32** mit WLAN und BLE, getestet mit *AZDelivery ESP32 D1 Mini NodeMCU* (ESP32-WROOM-32)
- Ein ESP8266 (z. B. D1 Mini mit ESP8266-12F) funktioniert **nicht**, er hat kein Bluetooth
- 5-V-Netzteil mit mindestens 1 A (WLAN und BLE gleichzeitig erzeugen Stromspitzen)

## Kompilieren (Arduino IDE)

| Einstellung | Wert |
|---|---|
| ESP32-Core | 3.x (getestet 3.1.1) |
| Board | „ESP32 Dev Module“ oder „WEMOS D1 MINI ESP32“ |
| Partition Scheme | **Minimal SPIFFS (1.9MB APP with OTA)** |
| Bibliotheken | **NimBLE-Arduino** 2.x (h2zero, getestet 2.3.0), **PubSubClient** (Nick O'Leary) |

1. Optional: `Heizung_BLE2MQTT/secrets.example.h` nach **`secrets.h`** kopieren und Fallback-WLANs bzw. die Heizungs-MAC eintragen. `secrets.h` steht in `.gitignore`. Ohne `secrets.h` läuft alles über die Web-Konfiguration.
2. `Heizung_BLE2MQTT/Heizung_BLE2MQTT.ino` öffnen, kompilieren und flashen.

Spätere Updates gehen über **Update** im Web-Interface: in der Arduino IDE *Sketch → Kompilierte Binärdatei exportieren* und die `.bin` hochladen.

### Fertige Firmware (ohne Arduino IDE)

Zu jedem [Release](../../releases) baut GitHub die Firmware automatisch und hängt zwei Dateien an:

| Datei | Verwendung |
|---|---|
| `Heizung_BLE2MQTT_vX.Y.Z_OTA.bin` | Update über die Web-Oberfläche (**Update**) |
| `Heizung_BLE2MQTT_vX.Y.Z_USB-komplett.bin` | Erstes Flashen per USB an Adresse `0x0`, z. B. mit `esptool.py write_flash 0x0 <datei>` oder dem [ESP Web Flasher](https://espressif.github.io/esptool-js/) |

Der Release-Tag muss zur `FW_VERSION` im Sketch passen (`2.0.1` oder `v2.0.1`), sonst bricht der Build mit einer Fehlermeldung ab. Bei jedem Push auf `main` läuft zusätzlich ein Kompilier-Check (Ergebnis unter *Actions*).

## Erste Einrichtung

1. Der ESP öffnet das WLAN **`Dieselheizung`** (ohne Passwort)
2. Mit dem Handy verbinden und `http://192.168.4.1/config` aufrufen
3. WLAN auswählen (die Liste wird beim Start erstellt, „Neu suchen“ scannt erneut), Passwort, MQTT-Broker und die **BLE-MAC der Heizung** eintragen
4. Speichern. Der ESP startet neu und ist danach unter `http://dieselheizung.local` oder per IP erreichbar.

Die MAC der Heizung findest du z. B. mit der App *nRF Connect*. Die Heizung nimmt **nur eine BLE-Verbindung gleichzeitig** an: Zum Benutzen der Handy-App im Dashboard auf **BLE trennen** klicken.

## Heizzeiten

Unter **Heizzeiten** gibt es 8 Programme. Jedes hat Wochentage (Schnellwahl Mo–Fr, Sa–So, täglich), Startzeit, Dauer (5–720 min) und optional eine Leistungsstufe.

- Zur Startzeit wird die Heizung eingeschaltet und ggf. die Stufe gesetzt. Läuft sie nicht an, wird das Einschalten im Minutenabstand wiederholt (insgesamt bis zu drei Versuche).
- Nach Ablauf der Dauer wird sie ausgeschaltet. War sie beim Start schon an, bleibt sie an.
- Manuelles Ausschalten beendet die laufende Heizzeit.
- Der Laufzeit-Timer gilt zusätzlich.
- Die Uhrzeit kommt per NTP (Zeitzone Europa/Wien). Im Setup-WLAN gibt es keine Uhrzeit und daher keine Heizzeiten.

## Verbrauch, Heizleistung und Tank

Die Heizung meldet weder Verbrauch noch Leistung. Beides wird aus der **Leistungsstufe geschätzt**:

- Verbrauch: linear zwischen dem Wert bei Stufe 1 und Stufe 10 (Standard 0,16 / 0,62 l/h, vom Typenschild übernehmen). Zündung und Startphase zählen wie Stufe 1, Nachlauf wie aus.
- Heizleistung = Verbrauch × 9,9 kWh/l (Heizwert Diesel) × Wirkungsgrad (Standard 85 %).

Mit den Standardwerten ergibt Stufe 10 etwa 5,2 kW. Viele „8-kW“-Heizungen liefern real eher um die 5 kW.

Unter **Verbrauch** stellst du die Werte ein, siehst eine Tabelle je Stufe und richtest optional die **Tanküberwachung** ein (Tankinhalt in Litern, Warnschwelle in %). Der Tankstand wird mit dem geschätzten Verbrauch heruntergezählt, dazu kommt die Restlaufzeit bei aktueller Stufe.

**Kalibrieren:** Einmal voll tanken („bis voll getankt“), Heizung normal nutzen, beim nächsten Volltanken die nachgetankte Menge eintragen und „Verbrauch kalibrieren“ anhaken. Die Verbrauchswerte werden mit dem Verhältnis echt/berechnet korrigiert (mindestens 0,5 l Verbrauch, Faktor 0,5–2,0).

## MQTT

Topic-Präfix: Standard `Dieselheizung` (in der Konfiguration änderbar).

### Lesen

| Topic | Inhalt |
|---|---|
| `Dieselheizung/status` | Status als Zahl (siehe unten) |
| `Dieselheizung/status_text` | Status als Klartext |
| `Dieselheizung/power` | `true` bei Zündung, Einschalten oder Heizbetrieb |
| `Dieselheizung/leistung` | Leistungsstufe 0–10 |
| `Dieselheizung/spannung` | Spannung in V |
| `Dieselheizung/ausblastemp` | Ausblastemperatur in °C (0–255) |
| `Dieselheizung/raumtemp` | Raumtemperatur in °C (auch negativ) |
| `Dieselheizung/laufzeit` | Laufzeit des aktuellen Laufs in min |
| `Dieselheizung/betriebsstunden` | Betriebsstunden gesamt |
| `Dieselheizung/starts` | Anzahl Starts |
| `Dieselheizung/timer_rest` | Restzeit Laufzeit-Timer in min (0 = inaktiv) |
| `Dieselheizung/laufzeit_timer` | eingestellter Laufzeit-Timer in min (0 = aus) |
| `Dieselheizung/laufzeit_timer_text` | dasselbe als Text (`Aus`, `30 min`, `1 h` …) |
| `Dieselheizung/heizzeiten` | Heizzeiten aktiv (`true`/`false`) |
| `Dieselheizung/naechste_heizzeit` | z. B. `Morgen 06:00 · 60 min · Stufe 7` |
| `Dieselheizung/heizleistung` | geschätzte Heizleistung in kW (0 = aus) |
| `Dieselheizung/verbrauch` | geschätzter Dieselverbrauch in l/h |
| `Dieselheizung/diesel_heute`, `diesel_gesamt` | Diesel in l (heute ab Mitternacht) |
| `Dieselheizung/waerme_heute`, `waerme_gesamt` | Wärme in kWh |
| `Dieselheizung/tank_liter`, `tank_prozent` | Tankinhalt (nur mit Tanküberwachung) |
| `Dieselheizung/tank_restlaufzeit` | Restlaufzeit in h bei aktueller Stufe |
| `Dieselheizung/tank_warnung` | `true` unter der Warnschwelle |
| `Dieselheizung/ble` | BLE-Verbindung zur Heizung (`true`/`false`) |
| `Dieselheizung/ble_aktiv` | BLE eingeschaltet (`false` = für Handy-App getrennt) |
| `Dieselheizung/ble_rssi` | BLE-Signalstärke in dBm |
| `Dieselheizung/online` | Gateway online (Last Will, `false` bei Verbindungsverlust) |
| `Dieselheizung/system/uptime`, `ip`, `rssi`, `version` | Systeminfos |

### Schreiben

| Topic | Werte |
|---|---|
| `Dieselheizung/set/power` | `true`/`false`, `on`/`off`, `1`/`0`, `ein`/`aus` |
| `Dieselheizung/set/level` | Leistungsstufe `0`–`10` |
| `Dieselheizung/set/refresh` | beliebiger Wert: sofort Status abfragen |
| `Dieselheizung/set/laufzeit_timer` | Minuten (`0`, `30`, `60`, `90`, `120`, `180`, `240`, `360`, `480`) oder Text (`2 h`) |
| `Dieselheizung/set/timer_plus` | Minuten, um die der aktuelle Lauf verlängert wird (Standard 30) |
| `Dieselheizung/set/heizzeiten` | `true`/`false` |
| `Dieselheizung/set/ble` | `true`/`false` (BLE für die Handy-App trennen) |
| `Dieselheizung/set/tank_voll` | beliebiger Wert: Tank auf voll setzen |
| `Dieselheizung/set/getankt` | nachgetankte Liter (z. B. `4.5`) |
| `Dieselheizung/set/tank_liter` | Tankstand in Litern setzen |

Die `set/`-Topics zeigen zugleich den Istwert. So existieren die Datenpunkte im ioBroker-MQTT-Adapter von Anfang an und sind beschreibbar.

**Schutzmechanismen:** Gespeicherte (retained) Befehle werden beim Verbinden gelöscht. Werte in den ersten 5 s nach dem Verbinden und das Echo der eigenen Istwerte werden ignoriert. Ein Schaltbefehl wird nur ausgeführt, wenn er nicht älter als 10 s ist.

**Home Assistant:** In der Konfiguration „Home-Assistant-Discovery“ aktivieren. Dann erscheinen Sensoren, Schalter (Heizung, Heizzeiten), Leistungsstufe, Laufzeit-Timer und Buttons automatisch.

### Status-Werte

| Wert | Bedeutung |
|---|---|
| 0 | Aus |
| 1 | Zündung |
| 2 | Einschalten |
| 3 | Heizbetrieb |
| 4 | Ausschalten |

## Web-Interface

| Seite | Inhalt |
|---|---|
| `/` | Live-Dashboard mit Steuerung und Systeminfo |
| `/timer` | Heizzeiten |
| `/fuel` | Verbrauch, Tank, Kalibrierung, Tabelle je Stufe |
| `/config` | WLAN (mit Suche), MQTT, Heizungs-MAC, Laufzeit-Timer, Statistik zurücksetzen |
| `/update` | OTA-Firmware-Update mit Fortschrittsbalken |
| `/dp` | Diagnose: Rohdaten der letzten Antwort + Ereignisprotokoll |
| `/api` | alle Werte als JSON |

<img src="docs/dashboard-mobile.png" alt="Dashboard auf dem Handy (Beispieldaten)" width="300">

## Protokoll

Befehl (20 Byte): `02 41 00 0f 00 0b 00 04 00 12 0d 00 aa 55 0c 22` + `CMD WERT 00 PRÜFSUMME`

| Befehl | Bytes 16–19 |
|---|---|
| Status abfragen | `01 00 00 2f` |
| Einschalten | `03 01 00 32` |
| Ausschalten | `03 00 00 31` |
| Leistungsstufe n | `04 n 00 (32+n)` |

Antwort (Notification): Byte `0x05` Status, `0x09` Leistungsstufe, `0x0B` Spannung × 10, `0x0D` Ausblastemperatur (vorzeichenlos), `0x0F` Raumtemperatur (vorzeichenbehaftet). Die Diagnose-Seite zeigt alle Bytes, falls du weitere Felder findest.

## Sicherheitshinweise

- Eine Standheizung erzeugt Abgase. Fernsteuerung und Heizzeiten nur nutzen, wenn die Abgasführung in Ordnung ist und ein unbeaufsichtigter Betrieb sicher ist.
- Die Weboberfläche hat **keinen Passwortschutz**. Nur in einem vertrauenswürdigen Netz betreiben und nicht aus dem Internet erreichbar machen.
