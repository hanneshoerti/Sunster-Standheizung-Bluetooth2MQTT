# Arbeitsregeln für dieses Repo

- **Bei jeder Code-Änderung `FW_VERSION` erhöhen** (in `Heizung_BLE2MQTT/Heizung_BLE2MQTT.ino`) und einen Eintrag im Changelog-Kommentar oben im Sketch ergänzen. Schema: Fix = Patch (1.0.x), neue Funktion = Minor (1.x.0), großer Umbau = Major.
- Vor dem Ausliefern kompilieren (ESP32-Core 3.x, Board „ESP32 Dev Module“, Partition „Minimal SPIFFS (1.9MB APP with OTA)“, NimBLE-Arduino 2.x, PubSubClient).
- README bei neuen Funktionen, MQTT-Topics oder Web-Seiten mitziehen.
- Releases: Tag = `FW_VERSION` (z. B. `2.0.1`). Die GitHub Action `.github/workflows/build.yml` baut dann automatisch und hängt `_OTA.bin` und `_USB-komplett.bin` an. Bei neuer Core- oder Bibliotheksversion `ESP32_CORE`/`LIBS` dort mitziehen.
- Sprache von Code-Kommentaren, Oberfläche und README: Deutsch.
