// Optionale Zugangsdaten
// Diese Datei nach secrets.h kopieren und ausfuellen. secrets.h steht in .gitignore.
// Ohne secrets.h funktioniert alles genauso – dann nur ueber die Web-Konfiguration.

// Fallback-WLANs: werden probiert, wenn das WLAN aus der Web-Konfiguration nicht erreichbar ist
#define FIXED_SSID         ""
#define FIXED_PASS         ""
#define FIXED_SSID2        ""
#define FIXED_PASS2        ""

// BLE-MAC der Heizung als Vorgabe (z. B. mit nRF Connect ermitteln).
// Eine in der Web-Konfiguration gespeicherte MAC hat Vorrang.
#define DEFAULT_HEATER_MAC ""
