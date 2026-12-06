# Sunster Standheizung Bluetooth → MQTT Gateway

ESP32-Gateway für **Sunster China-Standheizungen** (Diesel), die sonst nur per Handy-App über Bluetooth (BLE) steuerbar sind.
Der ESP32 hält die BLE-Verbindung zur Heizung, stellt ein **Web-Dashboard** bereit und bindet die Heizung per **MQTT** an ioBroker (oder jedes andere Smarthome-System) an.

```
Heizung  <--BLE-->  ESP32  <--WLAN-->  MQTT-Broker / ioBroker
                      |
                      +--> Web-Dashboard, Konfiguration, OTA-Update
```

> Das Protokoll stammt aus eigenem Mitschnitt der App-Kommunikation (Service `FFE0`, Characteristic `FFE1`).
> Getestet mit einer Sunster-Heizung; andere Modelle können abweichen. Nutzung auf eigene Gefahr – es wird ein Gerät mit Brennstoff und offener Flamme geschaltet.

## Funktionen

- Statusabfrage per BLE (Standard alle 10 s): Status, Leistungsstufe, Spannung, Ausblas- und Raumtemperatur
- Ein/Aus und Leistungsstufe 0–10 per MQTT oder Web-Dashboard
- Web-Dashboard mit Live-Werten und Steuerung
- Konfigurationsseite mit WLAN-Suche, MQTT, Heizungs-MAC, Intervallen und Hostname
- OTA-Firmware-Update über die Weboberfläche (`.bin` hochladen)
- Setup-WLAN `Dieselheizung` beim ersten Start oder wenn das WLAN nicht erreichbar ist

## Hardware

- Beliebiger **ESP32** mit WLAN und BLE, z. B. *AZDelivery ESP32 D1 Mini NodeMCU* (ESP32-WROOM-32)
- Ein ESP8266 (z. B. D1 Mini mit ESP8266-12F) funktioniert **nicht**, er hat kein Bluetooth

## Installation (Arduino IDE)

1. ESP32-Boardpaket installieren, Board **ESP32 Dev Module** wählen
2. **Partition Scheme:** `Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)` (sonst ist der Flash für BLE + WLAN + Webserver + OTA zu klein)
3. Bibliotheken über den Library-Manager installieren:
   - `NimBLE-Arduino` (h2zero)
   - `PubSubClient` (Nick O'Leary)
4. `Heizung_BLE2MQTT/Heizung_BLE2MQTT.ino` öffnen (der Ordnername muss dem Sketchnamen entsprechen), flashen

## Erste Einrichtung

1. Der ESP öffnet das WLAN **`Dieselheizung`** (ohne Passwort)
2. Mit dem Handy verbinden und `http://192.168.4.1/config` aufrufen
3. WLAN auswählen (die Liste wird beim Start gescannt, „Neu suchen“ startet einen neuen Scan), Passwort, MQTT-Broker und die **BLE-MAC der Heizung** eintragen
4. Speichern, der ESP startet neu und verbindet sich mit dem WLAN. Danach erreichbar unter `http://dieselheizung.local` oder per IP.

Die MAC der Heizung findest du z. B. mit einer BLE-Scanner-App (nRF Connect o. ä.). Der Standardwert im Code ist nur ein Platzhalter und muss angepasst werden.

Die Heizung nimmt vermutlich **nur eine BLE-Verbindung gleichzeitig** an. Solange der ESP verbunden ist, funktioniert die Handy-App nicht.

## MQTT

Standard-Präfix: `Dieselheizung` (in der Konfiguration änderbar)

| Topic | Richtung | Beschreibung |
|---|---|---|
| `Dieselheizung/status` | lesen | Status als Zahl (siehe unten) |
| `Dieselheizung/status_text` | lesen | Status als Klartext |
| `Dieselheizung/leistung` | lesen | Leistungsstufe 0–10 |
| `Dieselheizung/spannung` | lesen | Spannung in V |
| `Dieselheizung/ausblastemp` | lesen | Ausblastemperatur in °C |
| `Dieselheizung/raumtemp` | lesen | Raumtemperatur in °C |
| `Dieselheizung/ble` | lesen | BLE-Verbindung zur Heizung (`true`/`false`) |
| `Dieselheizung/online` | lesen | Gateway online (Last Will, `false` bei Verbindungsverlust) |
| `Dieselheizung/system/uptime` | lesen | Laufzeit in Sekunden |
| `Dieselheizung/system/ip` | lesen | IP-Adresse |
| `Dieselheizung/system/rssi` | lesen | WLAN-Signalstärke in dBm |
| `Dieselheizung/set/power` | schreiben + lesen | `true`/`false`, `on`/`off`, `1`/`0`, `ein`/`aus` |
| `Dieselheizung/set/level` | schreiben + lesen | Leistungsstufe `0`–`10` |
| `Dieselheizung/set/refresh` | schreiben | beliebiger Wert: sofort Status abfragen |

`set/power` und `set/level` zeigen zugleich den Istwert (`set/power` = `true` bei Zündung, Einschalten oder Heizbetrieb). So existiert der Datenpunkt im ioBroker-MQTT-Adapter von Anfang an und ist beschreibbar.

**Schutzmechanismen:** Das Echo der eigenen Istwerte und Werte in den ersten 5 s nach dem MQTT-Verbinden werden ignoriert. Ein Schaltbefehl wird nur ausgeführt, wenn er nicht älter als 10 s ist. Ein Befehl, der den aktuellen Zustand nicht ändern würde, wird verworfen.

### Status-Werte

| Wert | Bedeutung |
|---|---|
| 0 | Aus |
| 1 | Zündung |
| 2 | Einschalten |
| 3 | Heizbetrieb |
| 4 | Ausschalten |

## Web-Oberfläche

| Seite | Zweck |
|---|---|
| `/` | Dashboard: Live-Werte, Ein/Aus, Leistungsstufe |
| `/config` | Konfiguration |
| `/update` | Firmware-Update (`.bin`) |
| `/api/status` | Status als JSON |

## Bekannte Einschränkungen

- Beim Scannen nach WLANs wechselt der ESP32 die Kanäle. Im Setup-WLAN kann die Verbindung des Handys dabei kurz abbrechen. Deshalb wird die Liste schon beim Start erstellt.
- Im Setup-WLAN (AP-Modus) gibt es kein MQTT, nur das Dashboard.
- Die Weboberfläche hat keine Authentifizierung. Nicht aus dem Internet erreichbar machen.
