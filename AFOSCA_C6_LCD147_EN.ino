/* AFOSCA - Anonymous Follower Scanner (c) MIT https://github.com/Jasu-tech
 *
 * Waveshare ESP32-C6-Touch-LCD-1.47 + GPS module (onboard TF slot and LiPo charger)
 * English build of AFOSCA_C6_LCD147. Same firmware, English display, log and web texts.
 * The onboard microSD (TF) slot shares the SPI bus with the display: SCK 1, MOSI 2, MISO 3, CS 4.
 * Every hit, alarm, report and track goes to the card; without a card only the display works.
 * The onboard QMI8658 (6-axis accelerometer + gyro, I2C 18/19) wakes the screen: upright pose
 * plus 3 taps. Only the accelerometer registers are read; the gyro is spare (e.g. raise-to-view).
 * This board's C6 radio hears only 2.4 GHz; the C5 branches below are kept for a C5 port.
 * SoftAP join behaviour is MAP8 as-is.
 *
 * Arduino: ESP32C6 Dev Module, USB CDC On Boot = Enabled, Flash 8MB, Huge APP.
 * USB CDC is mandatory: UART0 (GPIO16/17) belongs to the GPS.
 */

#include <NimBLEDevice.h>
#include <TinyGPS++.h>
#include <WiFi.h>
#include <Preferences.h>
#include <WebServer.h>
#include <SD.h>
#include <SPI.h>
#include <Wire.h>
#include <U8g2lib.h>            // before GFX: turns on U8g2 font support
#include <Arduino_GFX_Library.h>
#include "FS.h"
#include <time.h>
#include <set>
#include <map>
#include <vector>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <string>
#include <esp_wifi.h>
#include "driver/uart.h"
#include "BleQueue.h"
#include "OuiTable.h"  // PROGMEM OUI → vendor; optional small SD overrides at boot

// --- Kalman filter for RSSI stabilization (BLE + WiFi) ---
class KalmanFilter {
private:
    float _q;     // Process noise
    float _r;     // Measurement noise
    float _x;     // Estimated state (filtered RSSI)
    float _p;     // Estimation error
    float _k;     // Kalman Gain

public:
    KalmanFilter(float q, float r, float p, float initial_value) {
        _q = q;
        _r = r;
        _p = p;
        _x = initial_value;
    }

    float update(float measurement) {
        // 1. Prediction phase
        _p = _p + _q;

        // 2. Update phase (Kalman Gain)
        _k = _p / (_p + _r);
        _x = _x + _k * (measurement - _x);
        _p = (1.0f - _k) * _p;

        return _x;
    }

    float getState() const {
        return _x;
    }
};

// One Kalman filter per MAC address (BLE + WiFi)
std::map<String, KalmanFilter> rssiFilters;

// --- 1. SETTINGS & PINS ---
// ESP32-C5 compatible pin configuration
// Verify ESP32-C5 pinout and modify if needed!
// Hotspot SSID and password loaded from SD card (hotspot_config.txt)
String hotspot_ssid = "";
String hotspot_password = "";

// Static IP configuration (can be overridden from SD card)
IPAddress static_ip(192, 168, 43, 100);      // ESP32 static IP
IPAddress gateway(192, 168, 43, 1);          // Hotspot gateway (usually phone IP)
IPAddress subnet(255, 255, 255, 0);          // Subnet mask
IPAddress dns(192, 168, 43, 1);              // DNS server (usually same as gateway)
bool use_static_ip = false;                  // unused in SoftAP mode


#if !defined(CONFIG_IDF_TARGET_ESP32C6)
#error "AFOSCA_C6_LCD147 is for ESP32-C6 (Waveshare ESP32-C6-Touch-LCD-1.47)"
#endif
#if !ARDUINO_USB_CDC_ON_BOOT
#error "Set Tools > USB CDC On Boot = Enabled (UART0 GPIO16/17 is the GPS port)"
#endif

// Waveshare ESP32-C6-Touch-LCD-1.47 onboard TF slot (SPI shared with the LCD)
#define SD_MOSI 2
#define SD_MISO 3
#define SD_SCK  1
#define SD_CS   4

// LCD JD9853 172x320 on the same SPI bus: CS must stay HIGH or the panel answers SD traffic.
#define LCD_CS_PIN 14
#define LCD_DC_PIN 15
#define LCD_RST_PIN 22
#define LCD_BL_PIN 23
#define AFOSCA_DISPLAY_ENABLE 1
#define DISPLAY_ROTATION 0            // 2 = rotate 180 degrees
#define DISPLAY_SPI_HZ 40000000
#define DISPLAY_REFRESH_MS 1000UL
#define DISPLAY_BL_ON 170             // backlight 0..255
#define DISPLAY_BL_DIM 0              // 0 = backlight off, saves battery
#define DISPLAY_DIM_AFTER_MS 30000UL  // backlight off after 30 s; BOOT button or an alarm wakes it
#define DISPLAY_WAKE_BTN_PIN 9        // board BOOT button: wake, another press = next alarm
#define IMU_SDA_PIN 18                // QMI8658, same I2C as the touch chip
#define IMU_SCL_PIN 19
#define IMU_TAP_HIGH_MG 1800          // a spike above this counts as a tap
#define IMU_TAP_LOW_MG 1300           // must fall below this before the next tap
#define IMU_TAP_MAX_MS 80             // a longer spike is a swing, not a tap
#define IMU_TAP_GAP_MIN_MS 90
#define IMU_TAP_GAP_MAX_MS 500
#define IMU_TAP_WINDOW_MS 1200        // three taps within this wake the screen
#define IMU_RAISE_ENABLE 1            // raise to view
#define IMU_RAISE_UP_MG 800           // upright: gravity on the long axis (at least 0.8 g)
#define IMU_RAISE_FLAT_MG 500         // |z| above this = tilted or flat, not upright
#define IMU_RAISE_STABLE_MS 500       // the pose must hold this long
#define IMU_RAISE_AWAY_MS 1000        // and must have been another pose before that
#define IMU_RAISE_WINDOW_MS 4000      // how fresh the upright pose must be when taps arrive
#define DISPLAY_TAP_OFF_MS 30000UL    // turned off by hand: phone/alarm blink must not relight it
#define TOUCH_SDA_PIN 18              // AXS5106L, same I2C as the IMU
#define TOUCH_SCL_PIN 19
#define TOUCH_RST_PIN 20
#define TOUCH_INT_PIN 21
#define TOUCH_ADDR 0x63
#define TOUCH_HOLD_MS 5000            // while dark: a hold over 5 s opens the screen
#define TOUCH_SWIPE_MIN_PX 40         // while lit: a swipe browses pages
#define TOUCH_SWIPE_MAX_MS 900
#define TOUCH_SWIPE_FORWARD -1        // left to right = forward
#define TOUCH_SWIPE_GAP_MS 400        // two drags in a row: the second is finger bounce
#define TOUCH_DEBUG 1                 // 1 = touch chip raw bytes to Serial (for tuning)
#define DISPLAY_DARK_ON_BOOT 1        // 1 = dark after reset, no splash screen
#define BAT_CRITICAL_V 3.30f          // below this: flush buffers to the card and stop writing

// External GPS module on the 22-pin header UART pins (M100-5883 / AT5883-class)
// M100-5883 (u-blox M10, 3.3-5 V): "5V" pin -> 3V3 (VBAT sags below 3.3 V, VBUS is dead on battery), GND -> GND
// GPS TX  -> ESP_RXD (GPIO17)
// GPS RX  -> leave unconnected (listen-only)
#define GPS_RX_PIN 17  // ESP32 RX ← GPS module TX
#define GPS_TX_PIN 16  // ESP32 TX → GPS module RX (unused — listen-only)
#define GPS_BAUD 115200
#define AFOSCA_GPS_AUTO_BAUD 0  // 1 = hunt 9600/38400/115200/57600; 0 = fixed GPS_BAUD

// No RGB LED on this board.
#define AFOSCA_RGB_LED_ENABLE 0
#define RGB_LED_PIN -1

// Alarm feedback: no LED and no vibration on this board.
#define AFOSCA_ALERT_FX_ENABLE 1
#define AFOSCA_VIBRA_ENABLE 0
#define VIBRA_PIN -1
#define AFOSCA_ALERT_FX_LEVEL 3      // level that triggers the feedback

// LiPo: ETA6098 charges in hardware from USB-C. VBAT -> R21 200K / R22 100K -> GPIO0.
#define AFOSCA_BAT_ADC_ENABLE 1
#define BAT_ADC_PIN 0
#define AFOSCA_BAT_ADC_EN_ENABLE 0
#define BAT_ADC_EN_PIN -1
#define BAT_DIVIDER_RATIO 3.0f       // VBAT = ADC_mV/1000 * 3
#define BAT_V_EMPTY 3.00f            // LiPo empty
#define BAT_V_FULL  4.20f            // LiPo full

// Pipe-format stubs (UI header still has p[6]/p[7] slots; always zero)
const int deauthCount = 0;
const bool deauthAlarmActive = false;

// Timing constants
// SoftAP channel (must match WiFi.softAP)
const uint8_t AFOSCA_AP_CHANNEL = 6;
const char* AFOSCA_AP_SSID = "AFOSCA";
const char* AFOSCA_AP_PASS = "afosca1234";

const unsigned long WIFI_SCAN_INTERVAL = 15000;
const unsigned long WIFI_SCAN_INTERVAL_AP = 12000;  // same-ch only while phone on SoftAP
const unsigned long WIFI_ALLCH_WHEN_IDLE_MS = 90000;  // all-ch sweep only if no SoftAP client
const unsigned long BLE_SCAN_INTERVAL = 8000;
const unsigned long GPS_UPDATE_INTERVAL = 10000;
const float MIN_GPS_SPEED_KMH = 2.0;
const float MIN_DISTANCE_M = 10.0;
const uint32_t BLE_SCAN_DURATION = 3;
const int DATA_UPDATE_INTERVAL = 25000;  // SoftAP: less frequent poll = snappier nav
const unsigned long RADIO_COOLDOWN_MS = 1500;  // C5 one radio: gap after WiFi↔BLE handoff
// UI may wait — scanning + SD logging are higher priority than SoftAP snappiness
const unsigned long HTTP_PRIORITY_MS = 2000;   // brief quiet after HTML (do not block SoftAP rejoin)
const unsigned long HTTP_POLL_PRIORITY_MS = 0; // /get_data must not pause radio
// stationNum can flicker 0 between SPA requests — suppress NEW scans only (not SoftAP listen).
const unsigned long SOFTAP_SCAN_SUPPRESS_MS = 3000UL;
const unsigned long FINDINGS_SAVE_INTERVAL_MS = 60000;  // flush ALL findings to SD every 60s
volatile unsigned long radioCooldownUntil = 0;
unsigned long httpPriorityUntil = 0;

struct ReportPt { float la; float lo; time_t ep; };

struct TrackingInfo {
    unsigned long lastSeen = 0;       // millis (runtime / encounter gaps)
    time_t lastSeenEpoch = 0;         // wall clock for SD age across reboot
    time_t firstSeenEpoch = 0;
    int lastRSSI = -100;
    double lastLat = 0.0;
    double lastLon = 0.0;
    double totalDist = 0.0;
    String type = "";
    String name = "";
    bool isRouter = false;
    bool needsSave = false;
    unsigned long firstSeen = 0;
    int hitCount = 0;
    int encounterCount = 1;
    unsigned long lastEncounterStart = 0;
    unsigned long lastEncounterEnd = 0;
    double encounterLat = 0.0;  // V2.MAP1: Last encounter (kept for compatibility)
    double encounterLon = 0.0;  // V2.MAP1: Last encounter (kept for compatibility)
    // V2.MAP1: List of all encounter coordinates (lat, lon pairs)
    std::vector<std::pair<double, double>> encounterCoordinates;
    std::vector<time_t> encounterWhen;
    int minRSSI = -100;
    int maxRSSI = -100;
    // BLE-specific data
    String serviceUUIDs = "";      // Comma-separated list of service UUIDs
    String manufacturerData = "";  // Hex-encoded manufacturer data
    uint16_t manufacturerId = 0;   // Manufacturer ID (e.g., 0x004C = Apple)
    uint8_t appleAdTypes = 0;      // bit0 = Find My (0x12), bit1 = another Apple type (0x10 etc.)
    uint8_t findMyHits = 0;        // how many Find My ads from this address
    uint8_t alertLevel = 0;        // 0 no alarm, 1 along, 2 again, 3 confirmed
    uint8_t alertReason = 0;       // 0 log 1 along 2 again 3 confirmed 4 place 5 passerby 6 own
    uint8_t closeSegments = 0;
    uint8_t placeCount = 0;
    unsigned long lastCloseMs = 0;
    unsigned long lastMoveLogMs = 0;   // previous SIIRTO row, so a 150 m step does not flood the log
    double segmentLat = 0.0;
    double segmentLon = 0.0;
    bool locLastKnown = false;
   // V2.4.5: Persistence Score fields
    float persistenceScore = 0.0;  // Combined threat score (0.0-1.0)
    bool timeWindow1 = false;      // Seen in last 0-5 minutes
    bool timeWindow2 = false;      // Seen in last 5-10 minutes
    bool timeWindow3 = false;      // Seen in last 10-20 minutes
    unsigned long windowUpdateTime = 0;  // Last time windows were updated
    int rssiSum = 0;               // Sum of RSSI values for variance calc
    long rssiSumSq = 0;             // Sum of squared RSSI for variance calc
    int rssiSampleCount = 0;       // Number of RSSI samples
    int appearanceCount = 0;       // Appearances in last 20 minutes
    // V2.4.5: WiFi channel for frequency detection (1-13 = 2.4 GHz, 36+ = 5 GHz)
    int wifiChannel = 0;           // WiFi channel (0 = unknown)
};

unsigned long safeTimeDiff(unsigned long now, unsigned long past) {
    if (now >= past) {
        return now - past;
    } else {
        return (ULONG_MAX - past) + now + 1;
    }
}

// Unix epoch must be >= this to count as "time synced" (2024-01-01)
const time_t AFOSCA_MIN_VALID_EPOCH = 1704067200;
const time_t AFOSCA_SEVEN_DAYS_SEC = 7L * 24L * 60L * 60L;

time_t getUnixTime() {
    time_t t = time(nullptr);
    if (t < AFOSCA_MIN_VALID_EPOCH) return 0;
    return t;
}

bool unixTimeValid() {
    return getUnixTime() != 0;
}

void touchSeenTimestamps(TrackingInfo& info, unsigned long nowMs) {
    info.lastSeen = nowMs;
    time_t u = getUnixTime();
    if (u) {
        info.lastSeenEpoch = u;
        if (info.firstSeenEpoch == 0) info.firstSeenEpoch = u;
    }
}

String sanitizeCsvField(const String& s) {
    String o;
    o.reserve(s.length());
    for (size_t i = 0; i < s.length(); i++) {
        char c = s.charAt(i);
        if (c == ',' || c == '\n' || c == '\r' || c == '|') c = ' ';
        o += c;
    }
    return o;
}

String formatEncounterCoords(const std::vector<std::pair<double, double>>& coords, const std::vector<time_t>& when) {
    String out;
    for (size_t i = 0; i < coords.size(); i++) {
        if (i) out += '|';
        out += String(coords[i].first, 6);
        out += ':';
        out += String(coords[i].second, 6);
        if (i < when.size() && when[i] >= AFOSCA_MIN_VALID_EPOCH) {
            out += ':';
            out += String((unsigned long)when[i]);
        }
    }
    return out;
}

void parseEncounterCoords(const String& encounterCoords, std::vector<std::pair<double, double>>& out, std::vector<time_t>* when) {
    out.clear();
    if (when) when->clear();
    if (encounterCoords.length() == 0) return;
    int pipePos = 0;
    while (pipePos >= 0) {
        int nextPipe = encounterCoords.indexOf('|', pipePos);
        String coordPair = (nextPipe >= 0)
            ? encounterCoords.substring(pipePos, nextPipe)
            : encounterCoords.substring(pipePos);
        int sepPos = coordPair.indexOf(':');
        if (sepPos < 0) sepPos = coordPair.indexOf(';');
        if (sepPos < 0) sepPos = coordPair.indexOf(',');
        if (sepPos > 0) {
            String rest = coordPair.substring(sepPos + 1);
            int sep2 = rest.indexOf(':');
            String lonS = (sep2 >= 0) ? rest.substring(0, sep2) : rest;
            double lat = coordPair.substring(0, sepPos).toDouble();
            double lon = lonS.toDouble();
            time_t ep = 0;
            if (sep2 >= 0) {
                unsigned long v = strtoul(rest.substring(sep2 + 1).c_str(), NULL, 10);
                if (v >= (unsigned long)AFOSCA_MIN_VALID_EPOCH) ep = (time_t)v;
            }
            if (lat != 0.0 && lon != 0.0) {
                out.push_back({lat, lon});
                if (when) when->push_back(ep);
            }
        }
        pipePos = (nextPipe >= 0) ? nextPipe + 1 : -1;
    }
}

// Sighting trail on SD: a point when the user has moved, not on every hit.
// Encounter count stays on the 5 min / 500 m rule below.
const float TRACK_POINT_MIN_M = 50.0f;
const size_t TRACK_POINT_MAX = 40;
const int CLOSE_WIFI_RSSI = -70;
const int CLOSE_BLE_RSSI = -80;
const unsigned long ALERT_GAP_MS = 600000UL;  // 10 min, not a scan glitch
const float ALERT_MOVE_M = 150.0f;
const float WATCH_AGAIN_M = 200.0f;

static bool rememberTrackPoint(TrackingInfo& info, double lat, double lon, time_t when, bool stampIfMissing) {
    if (lat == 0.0 || lon == 0.0) return false;
    if (!info.encounterCoordinates.empty()) {
        const auto& last = info.encounterCoordinates.back();
        if (TinyGPSPlus::distanceBetween(last.first, last.second, lat, lon) < TRACK_POINT_MIN_M) {
            return false;
        }
    }
    if (stampIfMissing && when == 0) when = getUnixTime();
    info.encounterCoordinates.push_back({lat, lon});
    info.encounterWhen.push_back(when);
    while (info.encounterCoordinates.size() > TRACK_POINT_MAX) {
        info.encounterCoordinates.erase(info.encounterCoordinates.begin());
        if (!info.encounterWhen.empty()) info.encounterWhen.erase(info.encounterWhen.begin());
    }
    return true;
}

// Time order and 50 m thinning. Saving used to append the old and the new list back to back,
// so the same point appeared twice and the clock jumped backwards.
static void normalizeTrack(TrackingInfo& info) {
    const size_t n = info.encounterCoordinates.size();
    if (n < 2) return;
    std::vector<size_t> ix(n);
    for (size_t i = 0; i < n; i++) ix[i] = i;
    std::sort(ix.begin(), ix.end(), [&](size_t a, size_t b) {
        time_t ta = (a < info.encounterWhen.size()) ? info.encounterWhen[a] : 0;
        time_t tb = (b < info.encounterWhen.size()) ? info.encounterWhen[b] : 0;
        if (ta == tb) return a < b;
        if (ta == 0) return false;
        if (tb == 0) return true;
        return ta < tb;
    });
    std::vector<std::pair<double, double>> coords;
    std::vector<time_t> when;
    coords.reserve(n);
    when.reserve(n);
    for (size_t k = 0; k < n; k++) {
        const size_t i = ix[k];
        const double la = info.encounterCoordinates[i].first;
        const double lo = info.encounterCoordinates[i].second;
        const time_t tw = (i < info.encounterWhen.size()) ? info.encounterWhen[i] : 0;
        if (!coords.empty() &&
            TinyGPSPlus::distanceBetween(coords.back().first, coords.back().second, la, lo) < TRACK_POINT_MIN_M) {
            continue;
        }
        coords.push_back({la, lo});
        when.push_back(tw);
    }
    while (coords.size() > TRACK_POINT_MAX) {
        coords.erase(coords.begin());
        if (!when.empty()) when.erase(when.begin());
    }
    info.encounterCoordinates.swap(coords);
    info.encounterWhen.swap(when);
}

extern std::set<String> whitelist;

// The same radio also sends a second BSSID that differs only in the locally administered bit
// (e.g. 38:E1:F4:17:37:74 and 3A:E1:F4:17:37:74). A whitelisted device stays whitelisted.
static bool whitelistHit(const String& id) {
    if (whitelist.count(id) > 0) return true;
    if (id.length() < 3 || id.charAt(2) != ':') return false;
    auto hexVal = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        return -1;
    };
    int hi = hexVal(id.charAt(0));
    int lo = hexVal(id.charAt(1));
    if (hi < 0 || lo < 0) return false;
    char buf[3];
    snprintf(buf, sizeof(buf), "%02X", (((hi << 4) | lo) ^ 0x02));
    String alt = String(buf) + id.substring(2);
    return whitelist.count(alt) > 0;
}

static const char* alertWord(uint8_t reason) {
    switch (reason) {
        case 1: return "along";
        case 2: return "again";
        case 3: return "confirmed";
        case 4: return "place";
        case 5: return "passerby";
        case 6: return "own";
        default: return "log";
    }
}

// Short word for the display. Log rows still use the alertWord() strings.
static const char* displayReason(uint8_t reason) {
    switch (reason) {
        case 1: return "along";
        case 2: return "again";
        case 3: return "follows";
        default: return "";
    }
}

static int reasonRank(uint8_t r) {
    switch (r) {
        case 3: return 5;  // confirmed
        case 2: return 4;  // again
        case 1: return 3;  // along
        case 4: return 2;  // place
        case 5: return 1;  // passerby
        default: return 0;
    }
}

static uint8_t alertCode(const String& word) {
    if (word == "along") return 1;
    if (word == "again") return 2;
    if (word == "confirmed") return 3;
    if (word == "place") return 4;
    if (word == "passerby") return 5;
    if (word == "own") return 6;
    // Cards written by the Finnish build keep their levels on restore.
    if (word == "mukana") return 1;
    if (word == "uudestaan") return 2;
    if (word == "vahvistettu") return 3;
    if (word == "paikka") return 4;
    if (word == "ohikulku") return 5;
    if (word == "oma") return 6;
    return 0;
}

static int nthComma(const String& line, int n);
static String fieldAt(const String& line, int index);

// An alarm level must not vanish at power-off or RAM eviction: the floor is read from SD and NVS
// at boot and kept here, because TrackingInfo disappears when a device is dropped under the RAM cap.
std::map<String, uint8_t> persistedAlertLevel;
std::vector<String> pendingAlertLog;   // /alerts.txt rows waiting for a safe IO window
const size_t PENDING_ALERT_LOG_MAX = 24;
const size_t PERSISTED_ALERT_MAX = 16;
bool needsSaveWatchList = false;
bool needsSaveAlertNvs = false;
bool needsFlushAlertLog = false;
bool needsKmlFile = false;
unsigned long alertFxStart = 0;   // walk feedback: LED + vibration, non-blocking
bool alertFxActive = false;

static uint8_t persistedAlertFor(const String& id) {
    auto it = persistedAlertLevel.find(id);
    return (it == persistedAlertLevel.end()) ? 0 : it->second;
}

static void noteAlertPersist(const String& id, uint8_t level) {
    if (level < 1 || id.length() == 0) return;
    auto it = persistedAlertLevel.find(id);
    if (it != persistedAlertLevel.end()) {
        if (level > it->second) {
            it->second = level;
            needsSaveAlertNvs = true;
        }
        return;
    }
    if (persistedAlertLevel.size() >= PERSISTED_ALERT_MAX) {
        auto weakest = persistedAlertLevel.end();
        for (auto i = persistedAlertLevel.begin(); i != persistedAlertLevel.end(); ++i) {
            if (weakest == persistedAlertLevel.end() || i->second < weakest->second) weakest = i;
        }
        if (weakest == persistedAlertLevel.end() || weakest->second >= level) return;
        persistedAlertLevel.erase(weakest);
    }
    persistedAlertLevel[id] = level;
    needsSaveAlertNvs = true;
}

// Only queue the row - the SD write happens in the loop inside the softApLogIoOk() window.
static void queueAlertEvent(const char* ev, const String& id, const TrackingInfo& info,
                            uint8_t level, uint8_t reason) {
    if (pendingAlertLog.size() >= PENDING_ALERT_LOG_MAX) {
        pendingAlertLog.erase(pendingAlertLog.begin());
    }
    String row;
    row.reserve(128);
    row += String((unsigned long)getUnixTime());
    row += ',';
    row += ev;
    row += ',';
    row += (info.type.length() > 0) ? info.type : String("Unknown");
    row += ',';
    row += id;
    row += ',';
    row += sanitizeCsvField(info.name.length() > 0 ? info.name : String("Unknown"));
    row += ',';
    row += String((int)level);
    row += ',';
    row += alertWord(reason);
    row += ',';
    row += String(info.lastRSSI);
    row += ',';
    row += String(info.lastLat, 6);
    row += ',';
    row += String(info.lastLon, 6);
    pendingAlertLog.push_back(row);
    needsFlushAlertLog = true;
#if AFOSCA_ALERT_FX_ENABLE
    // Only a real level rise triggers the feedback - PALUU/SIIRTO must not blink the whole trip.
    if (level >= AFOSCA_ALERT_FX_LEVEL && strcmp(ev, "TASO") == 0) {
        alertFxStart = millis();
        alertFxActive = true;
    }
#endif
    Serial.print("[ALERT] ");
    Serial.println(row);
}

struct WatchItem {
    String id;
    double lat = 0;
    double lon = 0;
    uint8_t level = 0;
    time_t seen = 0;
};
static const int WATCH_MAX = 40;
static WatchItem watchList[WATCH_MAX];
static int watchCount = 0;

static int findWatch(const String& id) {
    for (int i = 0; i < watchCount; i++) {
        if (watchList[i].id == id) return i;
    }
    return -1;
}

static void rememberWatch(const String& id, double lat, double lon, uint8_t level) {
    if (level < 1 || id.length() == 0) return;
    int i = findWatch(id);
    if (i < 0) {
        if (watchCount >= WATCH_MAX) i = 0;
        else i = watchCount++;
        watchList[i].id = id;
        watchList[i].level = 0;
    }
    if (lat != 0.0 && lon != 0.0) {
        watchList[i].lat = lat;
        watchList[i].lon = lon;
    }
    if (level > watchList[i].level) watchList[i].level = level;
    time_t u = getUnixTime();
    if (u) watchList[i].seen = u;
    needsSaveWatchList = true;
}

static void updateTravelAlert(const String& id, TrackingInfo& info) {
    if (whitelistHit(id)) {
        info.alertLevel = 0;
        info.alertReason = 6;
        // Whitelisting also clears the persisted level, otherwise the old alarm would return at boot.
        if (persistedAlertLevel.erase(id) > 0) needsSaveAlertNvs = true;
        return;
    }
    // Boot / RAM eviction cleared TrackingInfo: restore the level reached earlier before deciding.
    const uint8_t floorLevel = persistedAlertFor(id);
    if (info.alertLevel < floorLevel) {
        info.alertLevel = floorLevel;
        const uint8_t floorReason = (floorLevel >= 3) ? 3 : floorLevel;
        if (reasonRank(info.alertReason) < reasonRank(floorReason)) info.alertReason = floorReason;
        // PALUU only when the device really was away for at least 10 min.
        // RAM eviction followed at once by the same signal is not a return.
        bool realReturn = false;
        const int wi0 = findWatch(id);
        const time_t nowU = getUnixTime();
        if (wi0 >= 0 && nowU && watchList[wi0].seen >= AFOSCA_MIN_VALID_EPOCH) {
            if ((nowU - watchList[wi0].seen) >= (time_t)(ALERT_GAP_MS / 1000UL)) realReturn = true;
            watchList[wi0].seen = nowU;
        }
        if (realReturn) queueAlertEvent("PALUU", id, info, floorLevel, info.alertReason);
    }
    const uint8_t prevLevel = info.alertLevel;
    const bool close = (info.type == "BLE") ? (info.lastRSSI >= CLOSE_BLE_RSSI)
                                             : (info.lastRSSI >= CLOSE_WIFI_RSSI);
    if (!close) {
        if (info.alertLevel == 0) info.alertReason = 0;
        return;
    }
    const unsigned long now = millis();
    const bool havePos = (info.lastLat != 0.0 && info.lastLon != 0.0);
    const bool gap = (info.lastCloseMs == 0) || (safeTimeDiff(now, info.lastCloseMs) > ALERT_GAP_MS);
    bool moved = false;
    if (havePos && info.segmentLat != 0.0) {
        moved = TinyGPSPlus::distanceBetween(info.segmentLat, info.segmentLon, info.lastLat, info.lastLon) >= ALERT_MOVE_M;
    }
    if (info.closeSegments == 0) {
        info.closeSegments = 1;
        info.placeCount = 1;
        if (havePos) {
            info.segmentLat = info.lastLat;
            info.segmentLon = info.lastLon;
        }
    } else if (moved) {
        if (info.closeSegments < 7) info.closeSegments++;
        if (info.placeCount < 7) info.placeCount++;
        info.segmentLat = info.lastLat;
        info.segmentLon = info.lastLon;
    } else if (gap) {
        info.alertReason = 4;
    }
    info.lastCloseMs = now;
    if (!moved && info.closeSegments < 2 && info.firstSeen != 0 &&
        safeTimeDiff(now, info.firstSeen) > ALERT_GAP_MS) {
        info.alertReason = 4;
    }

    uint8_t level = 0;
    uint8_t reason = 5;
    if (info.alertReason == 4 && info.closeSegments < 2) {
        reason = 4;
    } else if (info.closeSegments >= 3 || info.placeCount >= 3) {
        level = 3;
        reason = 3;
    } else if (info.closeSegments >= 2) {
        level = 1;
        reason = 1;
    }
    const int wi = findWatch(id);
    if (wi >= 0 && level < 2) {
        bool elsewhere = !havePos;
        if (havePos && watchList[wi].lat != 0.0) {
            elsewhere = TinyGPSPlus::distanceBetween(watchList[wi].lat, watchList[wi].lon, info.lastLat, info.lastLon) >= WATCH_AGAIN_M;
        }
        if (elsewhere && (gap || info.closeSegments >= 1)) {
            level = 2;
            reason = 2;
        }
    }
    if (level < info.alertLevel) level = info.alertLevel;  // a level once reached never falls
    if (reasonRank(reason) < reasonRank(info.alertReason)) reason = info.alertReason;
    info.alertLevel = level;
    info.alertReason = reason;
    if (level >= 1) {
        noteAlertPersist(id, level);
        if (gap || moved || info.closeSegments <= 2) rememberWatch(id, info.lastLat, info.lastLon, level);
        if (level > prevLevel) queueAlertEvent("TASO", id, info, level, reason);
        else if (moved &&
                 (info.lastMoveLogMs == 0 || safeTimeDiff(now, info.lastMoveLogMs) >= 120000UL)) {
            info.lastMoveLogMs = now;
            queueAlertEvent("SIIRTO", id, info, level, reason);
        }
    }
}

// Encounter detection constants
const unsigned long ENCOUNTER_GAP_MS = 300000;   // 5 min gap = new encounter
const float ENCOUNTER_DISTANCE_M = 500.0;        // 500m movement = new encounter

// Persistence Score constants (0-10min, 10-20min, 20-30min)
const unsigned long TIME_WINDOW_1_MS = 600000;   // 0-10 minutes
const unsigned long TIME_WINDOW_2_MS = 1200000;  // 10-20 minutes  
unsigned long TIME_WINDOW_3_MS = 1800000;  // 20-30 minutes (configurable - user can adjust from web UI)
const unsigned long WINDOW_UPDATE_INTERVAL = 30000;  // Update windows every 30 seconds

// V2.4.5: Default values for TIME_WINDOW_3_MS (saved to SD card)
const unsigned long TIME_WINDOW_3_DEFAULT = 1800000;  // 30 min (default)
const unsigned long TIME_WINDOW_3_1H = 3600000;       // 1 hour
const unsigned long TIME_WINDOW_3_2H = 7200000;       // 2 hours
const unsigned long TIME_WINDOW_3_4H = 14400000;      // 4 hours
const unsigned long TIME_WINDOW_3_8H = 28800000;      // 8 hours
const unsigned long TIME_WINDOW_3_12H = 43200000;     // 12 hours
const unsigned long TIME_WINDOW_3_24H = 86400000;     // 24 hours

// Persistence Score weights (total = 1.0)
const float WEIGHT_WINDOWS = 0.30;      // Time window presence (reduced from 0.35)
const float WEIGHT_ENCOUNTERS = 0.25;   // Encounter count (reduced from 0.30)
const float WEIGHT_RSSI_STABILITY = 0.15;  // RSSI variance (stability) (reduced from 0.20)
const float WEIGHT_FREQUENCY = 0.15;    // Appearance frequency (unchanged)
const float WEIGHT_DISTANCE = 0.15;     // V2.4.5: Distance proximity (closer = higher risk)

// Memory limits
// Heap is only ~50 kB after boot and each device costs ~0.6-1 kB: 450 would exhaust RAM in minutes (WiFi/pages die).
// When size > MAX_DEVICES_IN_RAM: flush to SD, then evict down to RAM_DEVICES_TARGET.
// SoftAP HTML needs headroom; the UI freezes when minFree collapses under scan+SD.
// Serial 16.12.: heap 68 kB and still a drop to 14 - the cap dated from the 50 kB days.
// Heap-based stepping in enforceDeviceLimit() does the protecting, not a fixed small cap.
const int MAX_DEVICES_IN_RAM = 32;
const int RAM_DEVICES_TARGET = 26;
// 0 = old findings stay on SD only (RAM heap too small); saveAllFindings() merges them back into the file
const int MAX_FINDINGS_TO_LOAD = 0;

// --- 2. GLOBALS ---
TinyGPSPlus gps;  // Used for coordinate storage and distance calculations
WebServer server(80);  // ESP32 WebServer handles one request at a time
Preferences preferences;  // NVS storage for filter state and other settings
// GPS+battery has no USB Serial. Persist last death so the phone UI / SD can show it.
char bootResetReason[24] = "OTHER";
uint32_t prevAliveSec = 0;
char prevResetReason[24] = "NONE";
// ESP32-C5: Using default SPI (Arduino core uses FSPI internally)
std::set<String> whitelist;
std::map<String, String> whitelistSavedName;  // MAC -> exact name from SD / add moment
std::map<String, String> whitelistSavedType;  // MAC -> BLE|WiFi|Unknown from SD / add
std::set<String> whitelistNameHide;           // exact names for O(1) main-page hide
std::set<String> knownRouters;
bool clearGetDataCache = false;               // SoftAP leave: drop /get_data sort cache
unsigned long softApHeapRecoverUntil = 0;     // no SD / BLE until heap recovers after SoftAP UI
bool hotspotAddedToWhitelist = false;  // Track if connected hotspot is already in whitelist 
std::map<String, TrackingInfo> potentialFollowers;
bool sdReady = false;
bool sdBootFailed = false;    // setup SD.begin never mounted — only then one-shot
bool sdRemountTried = false;  // one delayed SD.begin after boot fail — no 30s loop
bool filterEnabled = true;
int batPercent = -1;          // -1 = not measured yet; 0..100 LiPo estimate
float batVolts = 0.0f;
volatile bool bleScanInProgress = false;
// Safe shutdown state
bool safeShutdownRequested = false;  // User requested safe shutdown
bool safeShutdownReady = false;     // Safe to power off (no SD writes in progress)
bool batCriticalStop = false;       // battery below BAT_CRITICAL_V: flush to the card, stop writing
unsigned long lastGpsUpdate = 0;
double currentLat = 0.0, currentLon = 0.0;
double lastGoodLat = 0.0, lastGoodLon = 0.0;
bool haveLastGoodFix = false;
bool gpsValid = false;
bool gpsModuleDetected = false;
bool gpsRxTxSwapped = false;
unsigned long gpsSerialStartTime = 0;
unsigned long gpsLastDiagCheck = 0;
uint32_t gpsCharsAtLastCheck = 0;
bool gpsSwapWarningShown = false;
bool gpsNoDataWarningShown = false;
// M100-5883: try factory 9600, then 38400/115200; 57600 last (false lucky checksums).
// After full list, retry 9600 once — first pass can look "bad" from SoftAP UART noise.
const long gpsBaudRates[] = {9600, 38400, 115200, 57600};
const int gpsBaudRateCount = 4;
int gpsBaudIndex = 0;
long gpsCurrentBaud = GPS_BAUD;
bool gpsAutoBaudDone = false;
bool gpsBaudConfirmed = false;       // solid pass/fail (+ fix/sats) — only then stop hunting
bool gpsBaudChangePending = false;   // SoftAP deferred switch
bool gpsBaudLoadedFromNvs = false;   // if saved baud is wrong, full hunt from 9600
uint8_t gpsBaudHuntRound = 0;        // 0=first tour, 1=9600 retry round, then give up
uint32_t gpsPassAtBaudStart = 0;     // TinyGPS counters are cumulative — window vs these
uint32_t gpsFailAtBaudStart = 0;
uint32_t gpsCharsAtBaudStart = 0;
bool needsTripReport = false;
bool forceFindingsReport = false;
bool needsEventPage = false;
unsigned long eventPageNotBefore = 0;
uint8_t prevApStationsJoin = 0;
// After the phone leaves, SoftAP must stay on ch6. Immediate hop + SD report kills rejoin.
unsigned long apHoldCh6Until = 0;
// Cool-down after SoftAP client — stationNum can flicker 0 while phone still associated.
unsigned long lastSoftApClientMs = 0;
// After each WiFi/BLE burst: stay on SoftAP ch6 so phone can join ANY time (not hold-tied).
unsigned long softApBeaconDwellUntil = 0;
const unsigned long SOFTAP_BEACON_DWELL_MS = 4000UL;  // ≥4 s ch6 between radio bursts

bool softApHeavyIoOk() {
    // SD/NVS never while phone on SoftAP, post-drop quiet, or SoftAP beacon dwell.
    if (WiFi.softAPgetStationNum() > 0) return false;
    if (millis() < apHoldCh6Until) return false;
    if (millis() < softApBeaconDwellUntil) return false;
    if (lastSoftApClientMs != 0 && safeTimeDiff(millis(), lastSoftApClientMs) < 15000UL) return false;
    if (ESP.getFreeHeap() < 32000UL) return false;  // 40k blocked saves after devices filled RAM
    return true;
}

// Trip log may run during ch6 dwell. Phone-on, post-drop hold and low heap still block it.
bool softApLogIoOk() {
    if (WiFi.softAPgetStationNum() > 0) return false;
    if (millis() < apHoldCh6Until) return false;
    if (millis() < softApHeapRecoverUntil) return false;
    if (lastSoftApClientMs != 0 && safeTimeDiff(millis(), lastSoftApClientMs) < 15000UL) return false;
    if (ESP.getFreeHeap() < 30000UL) return false;
    if (ESP.getMaxAllocHeap() < 8000UL) return false;
    // NOT getMinFreeHeap(): it is the all-time low since boot and never recovers.
    // One tight moment on the phone page left the log permanently off.
    return true;
}

static void rebuildWhitelistNameHide() {
    whitelistNameHide.clear();
    for (auto const& kv : whitelistSavedName) {
        if (kv.second.length() > 0) whitelistNameHide.insert(kv.second);
    }
}

// Suppress starting WiFi/BLE scans only — must NOT replace SoftAP ch6 listen / rejoin.
bool softApSuppressNewScan() {
    if (WiFi.softAPgetStationNum() > 0) return true;
    if (millis() < apHoldCh6Until) return true;
    if (millis() < softApBeaconDwellUntil) return true;  // SoftAP joinable dwell
    if (lastSoftApClientMs != 0 &&
        safeTimeDiff(millis(), lastSoftApClientMs) < SOFTAP_SCAN_SUPPRESS_MS) return true;
    if (httpPriorityUntil != 0 && (long)(httpPriorityUntil - millis()) > 0) return true;
    return false;
}

// Restore SoftAP ch6 + dwell. NEVER touch channel while a station is associated.
static void softApArmBeaconDwell() {
    softApBeaconDwellUntil = millis() + SOFTAP_BEACON_DWELL_MS;
    if (WiFi.softAPgetStationNum() > 0) return;
    esp_wifi_set_channel(AFOSCA_AP_CHANNEL, WIFI_SECOND_CHAN_NONE);
}

bool inJoinQuiet() {
    uint8_t st = WiFi.softAPgetStationNum();
    if (st > 0) lastSoftApClientMs = millis();
    if (prevApStationsJoin > 0 && st == 0) {
        // Brief WPA/DHCP cleanup only — NOT "you may only rejoin during hold".
        apHoldCh6Until = millis() + 12000UL;
        needsTripReport = true;
        softApArmBeaconDwell();
    }
    prevApStationsJoin = st;
    if (st > 0) return false;  // phone associated: caller keeps radio on ch6
    // Quiet ONLY during short post-drop cleanup. Idle SoftAP stays joinable anytime:
    // scans are brief hops then softApArmBeaconDwell() (no 15/15 hold windows).
    if (millis() < apHoldCh6Until) return true;
    return false;
}

void handleSdReportFile();
void handleSdMapsFile();
void handleGetData();

bool httpClientBusy();  // defined below; battery must not ADC while SoftAP TCP is active

// LiPo % via optional VBAT divider → ADC. SoftAP-safe: idle only, short samples.
void updateBatteryLevel() {
#if !AFOSCA_BAT_ADC_ENABLE
    return;
#else
    if (WiFi.softAPgetStationNum() > 0) return;
    if (millis() < apHoldCh6Until) return;
    if (inJoinQuiet()) return;
    if (httpClientBusy()) return;

    static unsigned long lastBatMs = 0;
    unsigned long now = millis();
    if (batPercent >= 0 && safeTimeDiff(now, lastBatMs) < 30000UL) return;
    lastBatMs = now;

#if AFOSCA_BAT_ADC_EN_ENABLE
    pinMode(BAT_ADC_EN_PIN, OUTPUT);
    digitalWrite(BAT_ADC_EN_PIN, HIGH);
    delay(1);
#endif
    uint32_t sum = 0;
    for (int i = 0; i < 4; i++) {
        sum += analogReadMilliVolts(BAT_ADC_PIN);
    }
#if AFOSCA_BAT_ADC_EN_ENABLE
    digitalWrite(BAT_ADC_EN_PIN, LOW);
#endif

    float v = BAT_DIVIDER_RATIO * ((float)sum / 4.0f) / 1000.0f;
    batVolts = v;
    if (v < 2.50f || v > 4.60f) {
        batPercent = -1;
        return;
    }
    float pct = (v - BAT_V_EMPTY) * (100.0f / (BAT_V_FULL - BAT_V_EMPTY));
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    batPercent = (int)(pct + 0.5f);

    // A dying battery mid-write corrupts the file: flush buffers to the card and stop writing.
    // Same path as a safe shutdown - the radio and the SoftAP join are not touched.
    if (!batCriticalStop && v < BAT_CRITICAL_V) {
        batCriticalStop = true;
        safeShutdownRequested = true;
        Serial.printf("[BAT] %.2f V below limit - writes stopped, buffers flushed to card\n", v);
    }
#endif
}

static const char* resetReasonStr(esp_reset_reason_t rr) {
    switch (rr) {
        case ESP_RST_POWERON: return "POWERON";
        case ESP_RST_SW: return "SW";
        case ESP_RST_PANIC: return "PANIC";
        case ESP_RST_INT_WDT: return "INT_WDT";
        case ESP_RST_TASK_WDT: return "TASK_WDT";
        case ESP_RST_WDT: return "WDT";
        case ESP_RST_BROWNOUT: return "BROWNOUT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        default: return "OTHER";
    }
}

void persistBootDiagToSd() {
    if (!sdReady) return;
    File f = SD.open("/boot_diag.txt", FILE_APPEND);
    if (!f) f = SD.open("/boot_diag.txt", FILE_WRITE);
    if (!f) return;
    f.print("boot rr=");
    f.print(bootResetReason);
    f.print(" prev_rr=");
    f.print(prevResetReason);
    f.print(" prev_alive_s=");
    f.println(prevAliveSec);
    f.close();
}

// V2.MAP1: GPS source selection
enum GpsSource {
    GPS_SOURCE_DEVICE = 0,    // Device GPS only
    GPS_SOURCE_PHONE = 1,     // Phone GPS only
    GPS_SOURCE_BOTH = 2       // Both (phone first, then device)
};
GpsSource gpsSource = GPS_SOURCE_DEVICE;  // Hardware GPS on board; phone SoftAP often blocks geolocation
bool gpsSourceLocked = false;             // Allow switching in UI
unsigned long lastPhoneLocationUpdate = 0;  // Timestamp when phone location was last updated
// Flags for background SD card saves
bool needsSaveWhitelist = false;
bool needsSaveWhitelistNvs = false;  // NVS flash write is done from loop(), not inside HTTP handlers
bool needsSaveFilterNvs = false;     // never preferences.* inside SoftAP HTTP handlers
bool needsSaveGpsBaud = false;       // GPS confirm must NOT NVS/SD inline (Serial: baud save → SoftAP death)
bool needsSaveRouters = false;
bool wifiScanPending = false;
unsigned long wifiScanStartedMs = 0;  // global: client early-return must see stuck-scan timeout

bool httpClientBusy() {
    WiFiClient c = server.client();
    return c && c.connected();
}

bool reconnectInProgress = false;
bool needsSaveFindings = false;
bool needsReloadFindings = false;
unsigned long lastHttpResponseTime = 0;

bool httpPriorityActive() {
    if (httpClientBusy()) return true;
    if (httpPriorityUntil != 0 && (long)(httpPriorityUntil - millis()) > 0) return true;
    return false;
}

// Scanning is highest priority — do NOT abort BLE/WiFi for SoftAP UI
void stopRadioForHttp() {
    // intentionally empty (phone can wait; keep scanning)
}

void bumpHttpPriority() {
    lastHttpResponseTime = millis();
    if (HTTP_PRIORITY_MS > 0) {
        httpPriorityUntil = millis() + HTTP_PRIORITY_MS;
    }
}

void bumpHttpPollPriority() {
    lastHttpResponseTime = millis();
    // Do not pause radio for polls
}
volatile bool sdBusy = false;  // Prevents re-entrant SD operations during HTTP handlers
volatile unsigned long sdBusyStartTime = 0;  // Track when sdBusy was set (for timeout detection)
int sdFailCount = 0;  // Track consecutive SD failures
const int SD_FAIL_THRESHOLD = 3;  // After 3 consecutive failures, mark SD as not ready
unsigned long lastSdCheck = 0;
unsigned long lastCacheCleanup = 0;
unsigned long lastWindowUpdate = 0;  // V2.4.5: Last time window update
const unsigned long CACHE_CLEANUP_INTERVAL = 86400000UL;  // Check daily (24h in ms), removes entries >7 days old
const unsigned long SD_CHECK_INTERVAL = 30000;  // Check SD status every 30 seconds (reduced frequency to save SD card)

// SoftAP-safe SD OUI overrides: load once at boot into fixed RAM (no String map).
// Full Wireshark `_manuf.txt` (~2.6 MB / ~58k lines) is too large — refuse by size gate.
// Prefer small `/oui_overrides.txt` only. Never open full `_manuf.txt` (path removed).
// Never open SD for OUI during HTTP handlers or BLE callbacks.
// Keep table tiny — 160×24 B BSS ate SoftAP heap (boot ~47 kB).
static const int SD_OUI_MAX_ENTRIES = 40;
static const size_t SD_OUI_MAX_FILE_BYTES = 8UL * 1024UL;
static const size_t SD_OUI_NAME_LEN = 16;
struct SdOuiEntry {
    uint32_t oui;
    char name[SD_OUI_NAME_LEN];
};
static SdOuiEntry sdOuiTable[SD_OUI_MAX_ENTRIES];
static int sdOuiCount = 0;

// MAC vendor API integration (OPTIONAL - can be disabled by setting ENABLE_MACVENDORS_API to false)
// Primary: maclookup.app (general MAC addresses)
// Fallback: macaddress.io (if primary fails or returns no result)
#define ENABLE_MACVENDORS_API false  // Blocking HTTPS — off in MAP6
#define USE_FALLBACK_API false
#if ENABLE_MACVENDORS_API
const int MAX_OUI_CACHE_SIZE = 200;
std::map<String, String> ouiCache;
std::vector<String> macVendorsApiQueue;
const int MAX_API_QUEUE = 10;
unsigned long lastApiCall = 0;
const unsigned long API_CALL_INTERVAL = 2000;
#endif

// Router detection keywords
const char* routerKeywords[] = {
    "linksys", "tp-link", "asus", "d-link", "netgear", "huawei", 
    "zyxel", "telia", "dna", "elisa", "hotspot", "ap-", "wifi-", 
    "box-", "nokia", "zte", "fiber", "home", "mobile", "airties"
};
const int routerKeywordCount = sizeof(routerKeywords) / sizeof(routerKeywords[0]);

// Forward declarations
void processDevice(String type, String id, int rssi, String name = "", int wifiChannel = 0);
void processBleQueue();
void enforceDeviceLimit();
void eraseDeviceFully(const String& id);
void writeFindingsReportToSd();
void saveWatchList();
void loadWatchList();
void writeEventPage();
void saveAllFindings();
void updateGpsCoordinates();
void applyGpsClock();
void serviceGpsUart(int maxBytes, bool allowBaudSwitch);
void gpsMarkBaudWindowStart();
bool gpsBaudWindowSolid();
bool gpsBaudWindowBad();
void gpsApplyBaud(long baud, int indexHint);
bool gpsTryNextBaud(bool allowBaudSwitch);
void loadGpsBaudConfig();
void saveGpsBaudConfig();
void loadSdOuiOverrides();  // Boot-only SD OUI → fixed RAM (SoftAP-safe)
bool isRandomized(const String& mac);
void processMacVendorsApiQueue();  // Background API lookup (OPTIONAL - disabled if ENABLE_MACVENDORS_API is false)
void setRgbLed(uint8_t r, uint8_t g, uint8_t b);
// V2.4.5: Persistence Score functions
void updateTimeWindows();
void updateRssiVariance(TrackingInfo& info, int rssi);
float calculatePersistenceScore(const TrackingInfo& info);
int getPersistenceLevel(float score);
void updateAllPersistenceScores();
int getMaxPersistenceLevel();
String getPersistenceColor(int level);
String getBlinkClass(int level);
// V2.4.5: Distance estimation functions
float estimateBleDistance(int rssi);
float estimateWifiDistance(int rssi, int channel = 0, const String& name = "");
String formatDistance(float meters);

// RGB LED control using neopixelWrite (ESP32 Arduino Core 3.x)
void setRgbLed(uint8_t r, uint8_t g, uint8_t b) {
#if AFOSCA_RGB_LED_ENABLE
    neopixelWrite(RGB_LED_PIN, g, r, b);
#else
    (void)r; (void)g; (void)b;
#endif
}

// Walk feedback: ~2 s of red blinking and two vibration pulses. No delay() -
// called from the loop even while a phone is on the AP.
void serviceAlertFx() {
#if AFOSCA_ALERT_FX_ENABLE
    if (!alertFxActive) return;
    unsigned long t = safeTimeDiff(millis(), alertFxStart);
    if (t >= 2200UL) {
        alertFxActive = false;
        setRgbLed(0, 0, 0);
        #if AFOSCA_VIBRA_ENABLE
        digitalWrite(VIBRA_PIN, LOW);
        #endif
        return;
    }
    static bool lastLedOn = false;
    bool ledOn = (((t / 250UL) % 2) == 0);
    if (ledOn != lastLedOn) {
        lastLedOn = ledOn;
        setRgbLed(ledOn ? 255 : 0, 0, 0);
    }
    #if AFOSCA_VIBRA_ENABLE
    static bool lastVib = false;
    bool vib = (t < 400UL) || (t >= 700UL && t < 1100UL);
    if (vib != lastVib) {
        lastVib = vib;
        digitalWrite(VIBRA_PIN, vib ? HIGH : LOW);
    }
    #endif
#endif
}

// V2.4.5: Get highest persistence level among all devices
int getMaxPersistenceLevel() {
    int maxLevel = 1;
    for (const auto& pair : potentialFollowers) {
        const TrackingInfo& info = pair.second;
        // Skip whitelist and routers
        if (whitelistHit(pair.first) || info.isRouter) continue;
        int level = getPersistenceLevel(info.persistenceScore);
        if (level > maxLevel) maxLevel = level;
    }
    return maxLevel;
}


// Clean old entries from potentialFollowers (7 day retention via wall-clock epoch)
void cleanOldCacheEntries() {
    int removed = 0;
    time_t nowU = getUnixTime();

    for (auto it = potentialFollowers.begin(); it != potentialFollowers.end(); ) {
        String id = it->first;
        bool isWhitelisted = (whitelist.count(id) > 0);
        bool isRouter = (knownRouters.count(id) > 0 || it->second.isRouter);
        if (isWhitelisted || isRouter) {
            ++it;
            continue;
        }

        bool drop = false;
        if (nowU && it->second.lastSeenEpoch >= AFOSCA_MIN_VALID_EPOCH) {
            if ((time_t)(nowU - it->second.lastSeenEpoch) > AFOSCA_SEVEN_DAYS_SEC) {
                drop = true;
            }
        }

        if (drop) {
            rssiFilters.erase(id);
            it = potentialFollowers.erase(it);
            removed++;
        } else {
            ++it;
        }
    }

    if (removed > 0) {
        Serial.printf("[CLEANUP] Removed %d entries older than 7 days (epoch)\n", removed);
        needsSaveFindings = true;  // never inline SD from cleanup
    }
    enforceDeviceLimit();
}


void eraseDeviceFully(const String& id) {
    potentialFollowers.erase(id);
    rssiFilters.erase(id);
}

void enforceDeviceLimit() {
    // SoftAP pages die when minFree≈1–3 kB even if device count < MAX.
    // NEVER saveAllFindings() here — Serial showed Save↔Evict thrash → minFree≈1 kB → SoftAP death.
    int target = RAM_DEVICES_TARGET;
    uint32_t heap = ESP.getFreeHeap();
    if (heap < 45000UL) target = 20;   // middle step: do not drop straight to 12
    if (heap < 36000UL) target = 12;
    if (heap < 30000UL) target = 8;
    if (heap < 25000UL) target = 6;

    bool overCount = ((int)potentialFollowers.size() > MAX_DEVICES_IN_RAM);
    bool lowHeap = (heap < 36000UL && (int)potentialFollowers.size() > target);
    if (!overCount && !lowHeap) return;

    needsSaveFindings = true;  // loop() rate-limits the actual SD write

    int evicted = 0;
    while ((int)potentialFollowers.size() > target) {
        String victim;
        for (int pass = 0; pass < 3 && victim.length() == 0; pass++) {
            unsigned long oldestAge = 0;
            for (const auto& pair : potentialFollowers) {
                // Whitelist/router IDs live in their sets — do NOT pin them forever in RAM.
                // Pass0: non-WL/non-router, unprotected. Pass1: same including WL. Pass2: anything oldest.
                if (pass < 2 && pair.first.endsWith("-TRACKER")) continue;  // a tracker stays
                    if (pass == 0) {
                    if (whitelist.count(pair.first) > 0) continue;
                    if (knownRouters.count(pair.first) > 0 || pair.second.isRouter) continue;
                    if (pair.second.needsSave) continue;
                    const TrackingInfo& ti = pair.second;
                    bool prot = (getPersistenceLevel(ti.persistenceScore) >= 3 ||
                                 ti.encounterCount >= 2 || ti.hitCount >= 10);
                    if (prot) continue;
                } else if (pass == 1) {
                    if (pair.second.needsSave) continue;
                    const TrackingInfo& ti = pair.second;
                    bool prot = (getPersistenceLevel(ti.persistenceScore) >= 3 ||
                                 ti.encounterCount >= 2 || ti.hitCount >= 10);
                    if (prot) continue;
                }
                unsigned long age = safeTimeDiff(millis(), pair.second.lastSeen);
                if (victim.length() == 0 || age > oldestAge) {
                    oldestAge = age;
                    victim = pair.first;
                }
            }
        }
        if (victim.length() == 0) break;
        eraseDeviceFully(victim);
        evicted++;
    }
    if (evicted > 0) {
        Serial.print("[MEM] Evicted ");
        Serial.print(evicted);
        Serial.print(" devices (heap=");
        Serial.print(ESP.getFreeHeap());
        Serial.print("), devices=");
        Serial.println(potentialFollowers.size());
    }
}

void drainBleQueue() {
    BlePending item;
    while (bleQueuePop(item)) { /* discard — no String/heap while SoftAP serves pages */ }
}

void processBleQueue() {
    // Phone on AP: drop ads only. processDevice() Strings stall TCP / drop assoc.
    if (WiFi.softAPgetStationNum() > 0) {
        drainBleQueue();
        return;
    }
    BlePending item;
    int processed = 0;
    // Cap per loop tick — 12 + String churn during BLE drove [MEM] Evicted thrash.
    while (processed < 6 && bleQueuePop(item)) {
        processed++;
        String addr = String(item.addr);
        addr.toUpperCase();
        String name = String(item.name);
        // Find My name before the alarm row. Otherwise PALUU/TASO reaches the log as Unknown,
        // because manufacturer data is read only after the processDevice call.
        if (name.length() == 0 && item.mfgId == 0x004C && item.mfgHex[4] && item.mfgHex[5]) {
            auto hx = [](char c) -> int {
                if (c >= '0' && c <= '9') return c - '0';
                if (c >= 'A' && c <= 'F') return c - 'A' + 10;
                return -1;
            };
            const int tHi = hx(item.mfgHex[4]);
            const int tLo = hx(item.mfgHex[5]);
            if (tHi >= 0 && tLo >= 0 && ((tHi << 4) | tLo) == 0x12) {
                const bool separated = (item.mfgHex[6] == '1' && item.mfgHex[7] == '9');
                bool seenOther = false;
                auto prev = potentialFollowers.find(addr);
                if (prev != potentialFollowers.end() && (prev->second.appleAdTypes & 0x02)) seenOther = true;
                if (seenOther) name = "Apple device (Find My + Nearby)";
                else name = separated ? "Apple Find My (Find My only)" : "Apple Find My (owner nearby)";
            }
        }
        processDevice("BLE", addr, (int)item.rssi, name);
        auto it = potentialFollowers.find(addr);
        if (it == potentialFollowers.end()) continue;
        if (item.serviceUUIDs[0]) it->second.serviceUUIDs = String(item.serviceUUIDs);
        if (item.mfgHex[0]) it->second.manufacturerData = String(item.mfgHex);
        if (item.mfgId > 0) it->second.manufacturerId = item.mfgId;
        // Apple Find My (AirTag etc.): 4C 00 <type> <length>. The address rotates about
        // every 15 min, so the MAC is useless as an identifier.
        //
        // Length 0x19 alone does NOT separate a tracker from a phone: current iOS sends Find My
        // ads from a powered-on phone as well (seen 16.12. on my own iPhone).
        // The tell is what else the same address sends: a phone and a Mac also radiate
        // Nearby Info (0x10) and other Apple types, an AirTag only type 0x12.
        if (item.mfgId == 0x004C && item.mfgHex[4] && item.mfgHex[5]) {
            auto hx = [](char c) -> int {
                if (c >= '0' && c <= '9') return c - '0';
                if (c >= 'A' && c <= 'F') return c - 'A' + 10;
                return -1;
            };
            const int tHi = hx(item.mfgHex[4]);
            const int tLo = hx(item.mfgHex[5]);
            if (tHi >= 0 && tLo >= 0) {
                const uint8_t adType = (uint8_t)((tHi << 4) | tLo);
                if (adType == 0x12) {
                    it->second.appleAdTypes |= 0x01;
                    if (it->second.findMyHits < 250) it->second.findMyHits++;
                } else {
                    it->second.appleAdTypes |= 0x02;   // Nearby Info etc. -> Apple device
                }
                const bool separated = (item.mfgHex[6] == '1' && item.mfgHex[7] == '9');
                const bool onlyFindMy = ((it->second.appleAdTypes & 0x02) == 0);
                if (adType == 0x12) {
                    if (onlyFindMy) {
                        it->second.name = separated ? "Apple Find My (Find My only)"
                                                    : "Apple Find My (owner nearby)";
                    } else {
                        it->second.name = "Apple device (Find My + Nearby)";
                    }
                }
                // A tracker only once the address has sent Find My only more than
                // once. A phone gives itself away with Nearby Info in seconds.
                if (adType == 0x12 && separated && onlyFindMy && it->second.findMyHits >= 3) {
                    processDevice("BLE", "FINDMY-TRACKER", (int)item.rssi, "Apple Find My tracker");
                }
            }
        }

        // Other trackers are recognised by service UUID. Their addresses rotate too,
        // so every type is collected as its own hit, exactly like Find My.
        if (item.serviceUUIDs[0]) {
            String uu = String(item.serviceUUIDs);
            uu.toUpperCase();
            const char* tid = nullptr;
            const char* tname = nullptr;
            if (uu.indexOf("FEED") >= 0 || uu.indexOf("FEEC") >= 0) {
                tid = "TILE-TRACKER";       tname = "Tile tracker";
            } else if (uu.indexOf("FD5A") >= 0 || uu.indexOf("FD59") >= 0) {
                tid = "SMARTTAG-TRACKER";   tname = "Samsung SmartTag";
            } else if (uu.indexOf("FD44") >= 0) {
                tid = "FINDMY-TRACKER";     tname = "Apple Find My accessory";
            } else if (uu.indexOf("FE2C") >= 0 && !item.hasFastPair) {
                // Fast Pair without a model ID = a tracker on the Google Find My Device network.
                // With a model ID (hasFastPair) it is a headset or similar, not a tracker.
                tid = "GOOGLE-TRACKER";     tname = "Google Find My Device";
            }
            if (tid) {
                if (it->second.name.length() == 0 || it->second.name == "Unknown") {
                    it->second.name = tname;
                }
                processDevice("BLE", tid, (int)item.rssi, tname);
            }
        }
        if (item.hasFastPair) {
            if (it->second.name.length() == 0 || it->second.name.indexOf("Fast Pair") < 0) {
                if (it->second.name.length() > 0) it->second.name += " [Fast Pair]";
                else {
                    it->second.name = "Fast Pair Device";
                    if (item.fastPairModelId > 0) {
                        char modelIdStr[12];
                        snprintf(modelIdStr, sizeof(modelIdStr), "%06X", item.fastPairModelId);
                        it->second.name += " (ModelID:0x";
                        it->second.name += modelIdStr;
                        it->second.name += ")";
                    }
                }
            }
        }
    }
    if (processed > 0) enforceDeviceLimit();
}

// --- 3. BLE CALLBACK HANDLER ---
// Counter for BLE discoveries
volatile int bleDevicesFoundThisScan = 0;
volatile int bleLastScanReason = 0;
volatile int bleLastScanCount = 0;
volatile bool bleScanEndPending = false;

class MyScanCallbacks: public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* advertisedDevice) {
        if (!advertisedDevice) return;
        BlePending item;
        memset(&item, 0, sizeof(item));
        {
            std::string addr = advertisedDevice->getAddress().toString();
            strncpy(item.addr, addr.c_str(), sizeof(item.addr) - 1);
        }
        item.rssi = (int8_t)advertisedDevice->getRSSI();

        if (advertisedDevice->haveName()) {
            std::string nm = advertisedDevice->getName();
            strncpy(item.name, nm.c_str(), sizeof(item.name) - 1);
        }

        // No Arduino String here — heap alloc in BLE task → Core Panic on C5.
        if (advertisedDevice->haveServiceUUID()) {
            int uuidCount = advertisedDevice->getServiceUUIDCount();
            size_t pos = 0;
            for (int i = 0; i < uuidCount && i < 4; i++) {
                std::string uuid = advertisedDevice->getServiceUUID(i).toString();
                if (uuid.find("FE2C") != std::string::npos || uuid.find("fe2c") != std::string::npos) {
                    item.hasFastPair = true;
                }
                if (i > 0 && pos + 1 < sizeof(item.serviceUUIDs)) item.serviceUUIDs[pos++] = ',';
                size_t n = uuid.size();
                if (pos + n >= sizeof(item.serviceUUIDs)) break;
                memcpy(item.serviceUUIDs + pos, uuid.c_str(), n);
                pos += n;
            }
        }

        if (advertisedDevice->haveManufacturerData()) {
            const std::string& mfgData = advertisedDevice->getManufacturerData();
            const size_t mlen = mfgData.size();
            if (mlen >= 2) {
                // Raw bytes via data() — avoids signed-char promotion quirks on char[]
                const uint8_t* mRaw = (const uint8_t*)mfgData.data();
                uint8_t b0 = mRaw[0];
                uint8_t b1 = mRaw[1];
                item.mfgId = (uint16_t)(b0 | ((uint16_t)b1 << 8));
                if (item.mfgId == 0x00E0 && mlen >= 5) {
                    uint8_t b2 = mRaw[2];
                    uint8_t b3 = mRaw[3];
                    uint8_t b4 = mRaw[4];
                    uint32_t mid = ((uint32_t)b2 << 16) | ((uint32_t)b3 << 8) | (uint32_t)b4;
                    if (mid > 0 && mid <= 0xFFFFFF) {
                        item.hasFastPair = true;
                        item.fastPairModelId = mid;
                    }
                }
                const int maxBytes = (int)((mlen < 20) ? mlen : 20);
                size_t hx = 0;
                static const char* hexd = "0123456789ABCDEF";
                for (int i = 0; i < maxBytes && hx + 2 < sizeof(item.mfgHex); i++) {
                    uint8_t b = mRaw[i];
                    item.mfgHex[hx++] = hexd[b >> 4];
                    item.mfgHex[hx++] = hexd[b & 0x0F];
                }
            }
        }
        bleDevicesFoundThisScan++;
        bleQueuePush(item);
    }

    void onScanEnd(const NimBLEScanResults& results, int reason) {
        (void)results;
        bleLastScanReason = reason;
        bleLastScanCount = bleDevicesFoundThisScan;
        bleDevicesFoundThisScan = 0;
        bleScanInProgress = false;
        bleScanEndPending = true;
    }
};

MyScanCallbacks myScanCallbacks;

// --- 4. DATA LOGIC ---
void saveList(const char* path, std::set<String>& list) {
    if (!sdReady) {
        Serial.println("SD card not ready - cannot save list");
        return;
    }
    if (safeShutdownRequested) {
        Serial.println("Safe shutdown requested - skipping save");
        return;
    }
    if (sdBusy) {
        Serial.println("SD busy - skipping save, will retry");
        return;
    }
    sdBusy = true;
    sdBusyStartTime = millis();
    
    // OPTIMIZED SPEED: Write directly to final file
    // Data is already in RAM, so this is just a backup to SD card
    // If write fails, data is still in RAM and will retry later
    
    unsigned long startTime = millis();
    const unsigned long SD_TIMEOUT_MS = 5000;  // 5 second timeout
    
    // Remove old file (if exists) - with timeout check
    if (millis() - startTime < SD_TIMEOUT_MS) {
        if (SD.exists(path)) {
            SD.remove(path);
        }
    }
    
    // Write directly to final file with retry logic and timeout
    File f;
    int retries = 3;
    while (retries > 0 && (millis() - startTime < SD_TIMEOUT_MS)) {
        f = SD.open(path, FILE_WRITE);
        if (f) break;
        retries--;
        if (retries > 0) {
            delay(50);  // Reduced delay
            yield();  // Allow web server to process
        }
    }
    
    if (!f || (millis() - startTime >= SD_TIMEOUT_MS)) {
        Serial.print("ERROR: Failed to open file for writing (timeout or retries): ");
        Serial.println(path);
        if (f) f.close();
        sdFailCount++;
        if (sdFailCount >= SD_FAIL_THRESHOLD) {
            Serial.println("[SD] Too many failures - marking SD as not ready for reinit");
            sdReady = false;
            sdFailCount = 0;
        }
        sdBusy = false;
        return;
    }
    sdFailCount = 0;
    
    // CHUNKED BUFFERING: Collect lines in RAM buffer, write chunks to SD card
    // This reduces flush() calls and corruption risk without excessive RAM usage
    const int CHUNK_SIZE = 50;  // Write 50 lines at a time
    String chunk = "";
    chunk.reserve(2048);  // Pre-allocate ~2KB for chunk (50 lines * ~40 bytes each)
    
    int written = 0;
    bool timeoutOccurred = false;
    for (auto const& id : list) {
        // Check timeout during write
        if (millis() - startTime >= SD_TIMEOUT_MS) {
            Serial.println("SD write timeout - closing file");
            timeoutOccurred = true;
            break;
        }
        
        // Add line to chunk buffer
        chunk += id;
        String savedName = "";
        String savedType = "";
        if (strcmp(path, "/whitelist.txt") == 0) {
            auto nit = whitelistSavedName.find(id);
            if (nit != whitelistSavedName.end()) savedName = nit->second;
            auto tit = whitelistSavedType.find(id);
            if (tit != whitelistSavedType.end()) savedType = tit->second;
        }
        auto it = potentialFollowers.find(id);
        if (it != potentialFollowers.end()) {
            String t = it->second.type;
            if (t != "BLE" && t != "WiFi" && t != "Unknown") {
                t = (t.indexOf("WiFi") >= 0 || t.indexOf("WIFI") >= 0) ? "WiFi" :
                    (t == "BLE" ? "BLE" : "Unknown");
            }
            if (t.length() == 0) t = savedType;
            if (t.length() == 0) t = "Unknown";
            chunk += ",";
            chunk += t;
            String n = it->second.name;
            n.trim();
            if (n.length() == 0) n = savedName;
            if (n.length() > 0) {
                chunk += ",";
                chunk += n;
            }
            if (strcmp(path, "/whitelist.txt") == 0) {
                if (n.length() > 0) whitelistSavedName[id] = n;
                if (t.length() > 0) whitelistSavedType[id] = t;
            }
        } else if (savedName.length() > 0 || savedType.length() > 0) {
            chunk += ",";
            chunk += (savedType.length() ? savedType : "Unknown");
            if (savedName.length() > 0) {
                chunk += ",";
                chunk += savedName;
            }
        }
        chunk += "\n";
        written++;
        
        // When chunk is full, write it to SD card and flush
        if (written % CHUNK_SIZE == 0) {
            f.print(chunk);
            f.flush();  // Flush after each chunk
            delay(10);  // Small delay to ensure flush completes
            chunk = "";  // Clear chunk buffer
            chunk.reserve(2048);  // Re-allocate for next chunk
        }
        
        // Yield every 10 items (NO server.handleClient - causes re-entrancy freeze!)
        if (written % 10 == 0) {
            yield();
        }
    }
    
    // Write remaining chunk if any
    if (chunk.length() > 0) {
        f.print(chunk);
        chunk = "";  // Free memory
    }
    
    // CRITICAL: Always flush and close file, even on timeout
    f.flush();  // Force write to SD card
    delay(10);  // Small delay to ensure flush completes
    f.close();  // CRITICAL: Always close file to prevent corruption
    delay(10);  // Small delay to ensure close completes
    
    // If timeout occurred, remove incomplete file
    if (timeoutOccurred) {
        Serial.println("SD write timeout - removing incomplete file");
        delay(50);  // Wait before removing
        if (SD.exists(path)) {
            SD.remove(path);
        }
        sdBusy = false;
        return;
    }
    
    // VERIFY that file exists and is not empty (with timeout)
    if (millis() - startTime < SD_TIMEOUT_MS) {
        if (!SD.exists(path)) {
            Serial.print("ERROR: File was not created: ");
            Serial.println(path);
            sdBusy = false;
            return;
        }
        
        File checkFile = SD.open(path, FILE_READ);
        if (!checkFile || checkFile.size() == 0) {
            Serial.print("ERROR: File is empty or invalid: ");
            Serial.println(path);
            if (checkFile) checkFile.close();
            SD.remove(path);  // Remove empty file
            sdBusy = false;
            return;
        }
        checkFile.close();
    }
    
    sdBusy = false;
    Serial.print("Saved ");
    Serial.print(written);
    Serial.print(" items to ");
    Serial.println(path);
}

void loadLists() {
    if (!sdReady) {
        Serial.println("loadLists: SD card not ready!");
        return;
    }
    if (sdBusy) {
        Serial.println("loadLists: SD busy, skipping");
        return;
    }
    sdBusy = true;  // Lock SD during load
    sdBusyStartTime = millis();
    
    unsigned long startTime = millis();
    const unsigned long SD_TIMEOUT_MS = 5000;  // 5 second timeout
    
    Serial.println("loadLists: Starting to load lists from SD card...");
    
    auto loader = [&](const char* path, bool isRouter) {
        Serial.print("loadLists: Checking for file: ");
        Serial.println(path);
        
        if (!SD.exists(path)) {
            Serial.print("loadLists: File does not exist: ");
            Serial.println(path);
            return 0;  // Return count of loaded items
        }
        
        Serial.print("loadLists: File exists, opening: ");
        Serial.println(path);
        
        File f = SD.open(path, FILE_READ);
        if (!f) {
            Serial.print("loadLists: ERROR - Failed to open file: ");
            Serial.println(path);
            sdFailCount++;
            if (sdFailCount >= SD_FAIL_THRESHOLD) {
                Serial.println("[SD] Too many load failures - marking SD as not ready");
                sdReady = false;
                sdFailCount = 0;
            }
            return 0;
        }
        sdFailCount = 0;
        
        Serial.print("loadLists: File opened successfully. Size: ");
        Serial.print(f.size());
        Serial.println(" bytes");
        
        int loaded = 0;
        int lineNum = 0;
        // CRITICAL: Add yield() calls to prevent web server from freezing
        while (f.available() && (millis() - startTime < SD_TIMEOUT_MS)) {
            lineNum++;
            String line = f.readStringUntil('\n');
            line.trim();
            
            // Skip empty lines
            if (line.length() == 0) continue;
            
            // MAC address should be at least 12 characters (XX:XX:XX:XX:XX:XX)
            if (line.length() < 12) {
                Serial.print("loadLists: Skipping line ");
                Serial.print(lineNum);
                Serial.print(" (too short): ");
                Serial.println(line);
                continue;
            }
            
            int comma = line.indexOf(',');
            String mac = (comma != -1) ? line.substring(0, comma) : line;
            String rest = (comma != -1) ? line.substring(comma + 1) : "";
            rest.trim();
            String name = rest;
            String savedType = "";
            // New: MAC,BLE,name  /  MAC,WiFi,name. Old: MAC  /  MAC,name
            int comma2 = rest.indexOf(',');
            String tok = (comma2 != -1) ? rest.substring(0, comma2) : rest;
            tok.trim();
            if (tok == "BLE" || tok == "WiFi" || tok == "Unknown") {
                savedType = tok;
                name = (comma2 != -1) ? rest.substring(comma2 + 1) : "";
            }
            mac.trim();
            name.trim();
            mac.toUpperCase();
            
            // Validate MAC address format (basic check)
            if (mac.length() < 12 || mac.length() > 17) {
                Serial.print("loadLists: Skipping invalid MAC on line ");
                Serial.print(lineNum);
                Serial.print(": ");
                Serial.println(mac);
                continue;
            }
            
            if (isRouter) {
                knownRouters.insert(mac);
            } else {
                whitelist.insert(mac);
                if (savedType.length() > 0) whitelistSavedType[mac] = savedType;
                if (name.length() > 0 && name != "Unknown" && name != "Unnamed") {
                    whitelistSavedName[mac] = name;
                }
            }
            // Do NOT seed potentialFollowers from WL/router files.
            // Serial: 19 WL stubs at boot → Save↔Evict thrash → minFree≈1 kB → SoftAP death on refresh.
            // Names: only patch if the MAC is already a live scan entry.
            if (potentialFollowers.count(mac)) {
                if (name.length() > 0) potentialFollowers[mac].name = name;
                potentialFollowers[mac].isRouter = isRouter;
                if (!isRouter && savedType.length() > 0 &&
                    (potentialFollowers[mac].type == "Unknown" ||
                     potentialFollowers[mac].type.length() == 0)) {
                    potentialFollowers[mac].type = savedType;
                }
            }
            (void)savedType;
            loaded++;
            
            // Yield every 10 items (NO server.handleClient - causes re-entrancy!)
            if (loaded % 10 == 0) {
                yield();
            }
        }
        f.close();
        
            Serial.print("loadLists: Loaded ");
            Serial.print(loaded);
            Serial.print(" items from ");
            Serial.println(path);
            
            // Debug: Print first few loaded items to verify
            if (loaded > 0) {
                Serial.print("loadLists: Sample items from ");
                Serial.print(path);
                Serial.print(": ");
                int printed = 0;
                for (auto const& mac : (isRouter ? knownRouters : whitelist)) {
                    if (printed++ < 3) {
                        Serial.print(mac);
                        if (potentialFollowers.count(mac) && potentialFollowers[mac].name.length() > 0) {
                            Serial.print(" (");
                            Serial.print(potentialFollowers[mac].name);
                            Serial.print(")");
                        }
                        Serial.print(" ");
                    }
                }
                Serial.println();
            }
            
            return loaded;
    };
    
    int whitelistCount = loader("/whitelist.txt", false);
    int routersCount = loader("/routers.txt", true);
    rebuildWhitelistNameHide();
    
    sdBusy = false;  // Release SD lock after load
    
    Serial.print("loadLists: Summary - Whitelist: ");
    Serial.print(whitelistCount);
    Serial.print(", Routers: ");
    Serial.print(routersCount);
    Serial.print(" (Total in memory - Whitelist: ");
    Serial.print(whitelist.size());
    Serial.print(", Routers: ");
    Serial.print(knownRouters.size());
    Serial.println(")");
}

// Cleanup function to remove orphaned temp files on startup
void cleanupTempFiles() {
    if (!sdReady) return;
    if (sdBusy) return;
    
    Serial.println("[CLEANUP] Removing orphaned temp files...");
    const char* tempFiles[] = {
        "/all_findings.txt.tmp",
        "/all_findings.txt.bak"
    };
    
    int removed = 0;
    for (int i = 0; i < 2; i++) {
        if (SD.exists(tempFiles[i])) {
            SD.remove(tempFiles[i]);  // Remove file (don't check return value)
            Serial.print("[CLEANUP] Removed: ");
            Serial.println(tempFiles[i]);
            removed++;
        }
    }
    
    if (removed == 0) {
        Serial.println("[CLEANUP] No orphaned temp files found");
    } else {
        Serial.print("[CLEANUP] Cleaned up ");
        Serial.print(removed);
        Serial.println(" temp file(s)");
    }
}

// Keep older findings that are not in RAM: copy lines from the existing file into the new temp file.
// Skips header, MACs already written from RAM, whitelisted MACs and entries older than 7 days.
// Returns false if the SD timeout (startTime + limitMs) was hit.
static bool appendOldFindingsToTemp(File& out, const char* oldPath, unsigned long startTime, unsigned long limitMs) {
    if (!SD.exists(oldPath)) return true;
    File in = SD.open(oldPath, FILE_READ);
    if (!in) return true;
    time_t nowU = getUnixTime();
    const int MAX_OLD_LINES = 1500;
    int kept = 0;
    int lineNo = 0;
    bool ok = true;
    while (in.available() && kept < MAX_OLD_LINES) {
        if (millis() - startTime >= limitMs) { ok = false; break; }
        String line = in.readStringUntil('\n');
        line.trim();
        lineNo++;
        if (lineNo == 1 && line.startsWith("TYPE,")) continue;  // header
        if (line.length() < 12) continue;
        int c1 = line.indexOf(',');
        if (c1 < 0) continue;
        String first = line.substring(0, c1);
        bool newFmt = (first == "BLE" || first == "WiFi" || first == "Unknown");
        String mac;
        String coords;
        time_t lastEp = 0;
        if (newFmt) {
            int c2 = line.indexOf(',', c1 + 1);
            if (c2 < 0) continue;
            mac = line.substring(c1 + 1, c2);
            // fields: TYPE,MAC,NAME,HIT,ENC,FIRST,LAST,COORDS -> LAST is after 6th comma
            int pos = c2;
            for (int k = 0; k < 4 && pos >= 0; k++) pos = line.indexOf(',', pos + 1);  // after NAME,HIT,ENC,FIRST
            if (pos >= 0) {
                int endL = line.indexOf(',', pos + 1);
                String lastS = (endL < 0) ? line.substring(pos + 1) : line.substring(pos + 1, endL);
                unsigned long v = strtoul(lastS.c_str(), NULL, 10);
                if (v >= (unsigned long)AFOSCA_MIN_VALID_EPOCH) lastEp = (time_t)v;
                if (endL >= 0 && endL + 1 < (int)line.length()) coords = line.substring(endL + 1);
                int tag = line.indexOf(",FIX,");
                if (tag < 0) tag = line.indexOf(",LAST,");
                if (tag < 0) tag = line.indexOf(",NONE,");
                if (tag >= 0) {
                    const int skip = (line.substring(tag, tag + 5) == ",FIX,") ? 5 : 6;
                    coords = line.substring(tag + skip);
                }
            }
        } else {
            mac = first;  // old format: MAC first, age unknown -> keep
        }
        mac.toUpperCase();
        if (mac.length() < 12 || mac.length() > 17) continue;
        // The old row alarm level is the truth: a RAM row must not write it back to zero.
        uint8_t oldAlert = 0;
        uint8_t oldReason = 0;
        if (newFmt && nthComma(line, 11) >= 0) {
            String lvlS = fieldAt(line, 7);
            if (lvlS.length() == 1) {
                int v = lvlS.toInt();
                if (v >= 1 && v <= 3) {
                    oldAlert = (uint8_t)v;
                    oldReason = alertCode(fieldAt(line, 8));
                }
            }
        }
        auto live = potentialFollowers.find(mac);
        if (live != potentialFollowers.end()) {
            if (oldAlert > 0 && !whitelistHit(mac)) {
                noteAlertPersist(mac, oldAlert);
                if (oldAlert > live->second.alertLevel) {
                    live->second.alertLevel = oldAlert;
                    if (oldReason > 0) live->second.alertReason = oldReason;
                }
            }
            // Same MAC is in RAM. Keep the card's older points, then today's.
            if (coords.length() > 0) {
                std::vector<std::pair<double, double>> oldPts;
                std::vector<time_t> oldWhen;
                parseEncounterCoords(coords, oldPts, &oldWhen);
                std::vector<std::pair<double, double>> fresh = live->second.encounterCoordinates;
                std::vector<time_t> freshWhen = live->second.encounterWhen;
                live->second.encounterCoordinates.clear();
                live->second.encounterWhen.clear();
                for (size_t pi = 0; pi < oldPts.size(); pi++) {
                    time_t tw = (pi < oldWhen.size()) ? oldWhen[pi] : 0;
                    rememberTrackPoint(live->second, oldPts[pi].first, oldPts[pi].second, tw, false);
                }
                for (size_t pi = 0; pi < fresh.size(); pi++) {
                    time_t tw = (pi < freshWhen.size()) ? freshWhen[pi] : 0;
                    rememberTrackPoint(live->second, fresh[pi].first, fresh[pi].second, tw, false);
                }
            }
            continue;
        }
        if (whitelistHit(mac)) continue;                   // whitelisted devices are not stored as findings
        if (nowU && lastEp >= AFOSCA_MIN_VALID_EPOCH && (time_t)(nowU - lastEp) > AFOSCA_SEVEN_DAYS_SEC) continue;
        if (oldAlert > 0) noteAlertPersist(mac, oldAlert);   // the level stays even when the device is not in RAM
        out.print(line);
        out.print("\n");
        kept++;
        if ((kept % 20) == 0) { yield(); }
    }
    in.close();
    return ok;
}

void saveAllFindings() {
    if (!sdReady) {
        Serial.println("SD card not ready - cannot save findings");
        return;
    }
    if (safeShutdownRequested) {
        Serial.println("Safe shutdown requested - skipping findings save");
        return;
    }
    if (sdBusy) {
        Serial.println("SD busy - skipping findings save, will retry");
        return;
    }
    // Hard rate-limit — eviction used to call this every few seconds (heap death).
    static unsigned long lastFindingsSaveMs = 0;
    if (lastFindingsSaveMs != 0 &&
        safeTimeDiff(millis(), lastFindingsSaveMs) < 45000UL) {
        needsSaveFindings = true;
        return;
    }
    if (WiFi.softAPgetStationNum() > 0 || millis() < apHoldCh6Until || !softApLogIoOk()) {
        needsSaveFindings = true;
        return;
    }
    lastFindingsSaveMs = millis();
    sdBusy = true;
    sdBusyStartTime = millis();
    
    const char* path = "/all_findings.txt";
    const char* tempPath = "/all_findings.txt.tmp";  // Use const char* to avoid encoding issues
    
    unsigned long startTime = millis();
    const unsigned long SD_TIMEOUT_MS = 4000;  // keep the join window; retry next dwell
    
    // Remove old temp file if it exists
    if (millis() - startTime < SD_TIMEOUT_MS) {
        if (SD.exists(tempPath)) {
            SD.remove(tempPath);
        }
    }
    
    // Write to temp file with retry logic and timeout
    File f;
    int retries = 3;
    while (retries > 0 && (millis() - startTime < SD_TIMEOUT_MS)) {
        f = SD.open(tempPath, FILE_WRITE);
        if (f) break;
        retries--;
        if (retries > 0) {
            delay(50);  // Reduced delay
            yield();  // Allow web server to process
        }
    }
    
    if (!f || (millis() - startTime >= SD_TIMEOUT_MS)) {
        Serial.println("ERROR: Failed to open findings temp file for writing (timeout or retries)");
        if (f) f.close();
        sdFailCount++;
        if (sdFailCount >= SD_FAIL_THRESHOLD) {
            Serial.println("[SD] Too many failures - marking SD as not ready for reinit");
            sdReady = false;
            sdFailCount = 0;
        }
        sdBusy = false;
        return;
    }
    sdFailCount = 0;
    
    // Write CSV header (MAP6.1: epoch + CSV-safe coords lat:lon|)
    f.println("TYPE,MAC,NAME,HIT_COUNT,ENC_COUNT,FIRST_SEEN,LAST_SEEN,ALERT,REASON,RSSI,LOC,ENCOUNTER_COORDS");
    
    const int CHUNK_SIZE = 50;
    String chunk = "";
    chunk.reserve(4096);
    
    int written = 0;
    bool timeoutOccurred = false;
    time_t nowU = getUnixTime();

    // Old lines first, so a MAC still in RAM inherits its earlier points before we write it.
    if (!appendOldFindingsToTemp(f, path, startTime, SD_TIMEOUT_MS)) {
        Serial.println("SD merge timeout - closing file");
        timeoutOccurred = true;
    }
    if (!timeoutOccurred) {
        for (auto& pair : potentialFollowers) {
            TrackingInfo& info = pair.second;
            if (info.lastLat != 0.0 && info.lastLon != 0.0) {
                rememberTrackPoint(info, info.lastLat, info.lastLon, 0, true);
            }
            normalizeTrack(info);
        }
    }

    for (auto const& pair : potentialFollowers) {
        if (millis() - startTime >= SD_TIMEOUT_MS) {
            Serial.println("SD write timeout - closing file");
            timeoutOccurred = true;
            break;
        }
        
        String id = pair.first;
        const TrackingInfo& info = pair.second;
        
        time_t firstEp = info.firstSeenEpoch;
        time_t lastEp = info.lastSeenEpoch;
        if (nowU) {
            if (lastEp < AFOSCA_MIN_VALID_EPOCH && info.lastSeen > 0) {
                unsigned long ageMs = safeTimeDiff(millis(), info.lastSeen);
                lastEp = nowU - (time_t)(ageMs / 1000UL);
            }
            if (firstEp < AFOSCA_MIN_VALID_EPOCH) {
                if (info.firstSeen > 0) {
                    unsigned long ageMs = safeTimeDiff(millis(), info.firstSeen);
                    firstEp = nowU - (time_t)(ageMs / 1000UL);
                } else {
                    firstEp = lastEp;
                }
            }
        }
        
        chunk += sanitizeCsvField(info.type);
        chunk += ",";
        chunk += id;
        chunk += ",";
        chunk += sanitizeCsvField(info.name.length() > 0 ? info.name : "Unknown");
        chunk += ",";
        chunk += String(info.hitCount);
        chunk += ",";
        chunk += String(info.encounterCount);
        chunk += ",";
        chunk += String((unsigned long)firstEp);
        chunk += ",";
        chunk += String((unsigned long)lastEp);
        chunk += ",";
        chunk += String((int)info.alertLevel);
        chunk += ",";
        chunk += alertWord(info.alertReason);
        chunk += ",";
        chunk += String(info.lastRSSI);
        chunk += ",";
        chunk += (info.lastLat == 0.0 ? "NONE" : (info.locLastKnown ? "LAST" : "FIX"));
        chunk += ",";
        chunk += formatEncounterCoords(info.encounterCoordinates, info.encounterWhen);
        chunk += "\n";
        written++;
        
        // When chunk is full, write it to SD card and flush
        if (written % CHUNK_SIZE == 0) {
            f.print(chunk);
            f.flush();  // Flush after each chunk
            delay(10);  // Small delay to ensure flush completes
            chunk = "";  // Clear chunk buffer
            chunk.reserve(4096);  // Re-allocate for next chunk
        }
        
        // Yield every 10 items (NO server.handleClient - causes re-entrancy freeze!)
        if (written % 10 == 0) {
            yield();
        }
    }
    
    // Write remaining chunk if any
    if (chunk.length() > 0) {
        f.print(chunk);
        chunk = "";  // Free memory
    }
    
    f.flush();  // Force write to SD card
    delay(10);  // Small delay to ensure flush completes
    f.close();  // CRITICAL: Always close file to prevent corruption
    delay(10);  // Small delay to ensure close completes
    
    // If timeout occurred, remove incomplete temp file
    if (timeoutOccurred) {
        Serial.println("SD write timeout - removing incomplete temp file");
        delay(50);  // Wait before removing
        if (SD.exists(tempPath)) {
            SD.remove(tempPath);
        }
        sdBusy = false;
        return;
    }
    
    // VERIFY that write succeeded
    if (!SD.exists(tempPath)) {
        Serial.println("ERROR: Findings temp file was not created");
        sdBusy = false;
        return;
    }
    
    File checkFile = SD.open(tempPath, FILE_READ);
    if (!checkFile || checkFile.size() == 0) {
        Serial.println("ERROR: Findings temp file is empty");
        if (checkFile) checkFile.close();
        SD.remove(tempPath);
        sdBusy = false;
        return;
    }
    checkFile.close();
    
    // Create backup
    const char* backupPath = "/all_findings.txt.bak";  // Use const char* to avoid encoding issues
    if (SD.exists(path)) {
        if (SD.exists(backupPath)) {
            SD.remove(backupPath);
        }
        File oldFile = SD.open(path, FILE_READ);
        if (oldFile) {
            File backupFile = SD.open(backupPath, FILE_WRITE);
            if (backupFile) {
                // Optimized: Use buffer for faster copying
                uint8_t buffer[512];
                size_t bytesRead;
                int copyCount = 0;
                while ((bytesRead = oldFile.read(buffer, sizeof(buffer))) > 0) {
                    backupFile.write(buffer, bytesRead);
                    copyCount++;
                    if (copyCount % 16 == 0) {
                        backupFile.flush();
                        yield();
                    }
                }
                backupFile.flush();  // Final flush before close
                delay(10);
                backupFile.close();
            }
            oldFile.close();
        }
        SD.remove(path);
    }
    
    // Copy temp file to final destination (optimized: use buffer for faster copying)
    // Note: f is already closed at this point (line 925)
    // Check timeout before starting copy
    if (millis() - startTime >= SD_TIMEOUT_MS) {
        Serial.println("SD operation timeout - skipping file copy");
        SD.remove(tempPath);
        sdBusy = false;
        return;
    }
    
    File srcFile = SD.open(tempPath, FILE_READ);
    if (!srcFile) {
        Serial.println("ERROR: Cannot read findings temp file");
        sdBusy = false;
        return;
    }
    
    File destFile = SD.open(path, FILE_WRITE);
    if (!destFile) {
        Serial.println("ERROR: Cannot create final findings file");
        srcFile.close();
        sdBusy = false;
        return;
    }
    
    // Larger SPI blocks = fewer calls; less SoftAP beacon starvation on big files
    uint8_t buffer[512];
    size_t bytesRead;
    int copyCount = 0;
    bool copyTimeout = false;
    while ((bytesRead = srcFile.read(buffer, sizeof(buffer))) > 0) {
        if (millis() - startTime >= SD_TIMEOUT_MS) {
            Serial.println("SD copy timeout - closing files");
            copyTimeout = true;
            break;
        }
        destFile.write(buffer, bytesRead);
        copyCount++;
        if (copyCount % 16 == 0) {
            destFile.flush();
            yield();
        }
    }
    
    // CRITICAL: Always flush and close files, even on timeout
    destFile.flush();  // Force write to SD card
    delay(10);  // Small delay to ensure flush completes
    destFile.close();  // CRITICAL: Always close files
    srcFile.close();   // CRITICAL: Always close files
    delay(10);  // Small delay to ensure close completes
    
    // If copy timeout occurred, remove incomplete files
    if (copyTimeout) {
        Serial.println("SD copy timeout - removing incomplete files");
        delay(50);  // Wait before removing
        if (SD.exists(path)) {
            SD.remove(path);
        }
        if (SD.exists(tempPath)) {
            SD.remove(tempPath);
        }
        sdBusy = false;
        return;
    }
    
    // Only remove temp file if copy succeeded
    delay(50);  // Wait before removing temp file
    if (SD.exists(tempPath)) {
        SD.remove(tempPath);
    }
    
    sdBusy = false;
    Serial.print("Saved ");
    Serial.print(written);
    Serial.println(" findings to /all_findings.txt");
    for (auto& pair : potentialFollowers) pair.second.needsSave = false;
    saveWatchList();
    // Report rebuild every ~10 min max — Serial showed REPORT after nearly every save,
    // heap minFree collapsed to ~500 during SoftAP HTML.
    static unsigned long lastEventPageReq = 0;
    if (lastEventPageReq == 0 || safeTimeDiff(millis(), lastEventPageReq) > 600000UL) {
        needsEventPage = true;
        needsKmlFile = true;
        eventPageNotBefore = millis() + 8000UL;
        lastEventPageReq = millis();
    }
}

// PC-friendly Google Maps HTTPS links (open in any browser)
String generateGoogleMapsUrl(const TrackingInfo& info, const String& deviceId, const String& deviceName, int threatLevel) {
    (void)threatLevel;
    (void)deviceId;
    (void)deviceName;
    std::vector<std::pair<double, double>> coordinates;
    if (info.encounterCoordinates.size() > 0) {
        coordinates = info.encounterCoordinates;
    } else if (info.encounterLat != 0.0 && info.encounterLon != 0.0) {
        coordinates.push_back({info.encounterLat, info.encounterLon});
    }
    if (info.lastLat != 0.0 && info.lastLon != 0.0) {
        if (coordinates.empty()) {
            coordinates.push_back({info.lastLat, info.lastLon});
        } else {
            double dist = TinyGPSPlus::distanceBetween(
                coordinates.back().first, coordinates.back().second, info.lastLat, info.lastLon);
            if (dist >= 10.0) coordinates.push_back({info.lastLat, info.lastLon});
        }
    }
    if (coordinates.empty()) return "";

    // One point: ?q=lat,lon — multi: /dir/lat,lon/lat,lon (works on PC Chrome/Edge/Firefox)
    if (coordinates.size() == 1) {
        String url = "https://www.google.com/maps?q=";
        url += String(coordinates[0].first, 6);
        url += ",";
        url += String(coordinates[0].second, 6);
        return url;
    }
    String url = "https://www.google.com/maps/dir/";
    for (size_t i = 0; i < coordinates.size(); i++) {
        if (i) url += "/";
        url += String(coordinates[i].first, 6);
        url += ",";
        url += String(coordinates[i].second, 6);
    }
    return url;
}

String googleMapsPointUrl(double lat, double lon) {
    String url = "https://www.google.com/maps?q=";
    url += String(lat, 6);
    url += ",";
    url += String(lon, 6);
    return url;
}

void loadWatchList() {
    if (!sdReady || !SD.exists("/watch.txt")) return;
    File f = SD.open("/watch.txt", FILE_READ);
    if (!f) return;
    watchCount = 0;
    while (f.available() && watchCount < WATCH_MAX) {
        String line = f.readStringUntil('\n');
        line.trim();
        int c1 = line.indexOf(',');
        int c2 = line.indexOf(',', c1 + 1);
        if (c1 <= 0 || c2 < 0) continue;
        // id,lat,lon[,level,seen] - an old 3-field row is read as level 1
        int c3 = line.indexOf(',', c2 + 1);
        int c4 = (c3 < 0) ? -1 : line.indexOf(',', c3 + 1);
        watchList[watchCount].id = line.substring(0, c1);
        watchList[watchCount].lat = line.substring(c1 + 1, c2).toDouble();
        watchList[watchCount].lon = (c3 < 0) ? line.substring(c2 + 1).toDouble()
                                             : line.substring(c2 + 1, c3).toDouble();
        uint8_t lvl = 1;
        time_t seen = 0;
        if (c3 >= 0) {
            String lvlS = (c4 < 0) ? line.substring(c3 + 1) : line.substring(c3 + 1, c4);
            int v = lvlS.toInt();
            if (v >= 1 && v <= 3) lvl = (uint8_t)v;
            if (c4 >= 0) {
                unsigned long ep = strtoul(line.substring(c4 + 1).c_str(), NULL, 10);
                if (ep >= (unsigned long)AFOSCA_MIN_VALID_EPOCH) seen = (time_t)ep;
            }
        }
        watchList[watchCount].level = lvl;
        watchList[watchCount].seen = seen;
        noteAlertPersist(watchList[watchCount].id, lvl);
        watchCount++;
    }
    f.close();
    Serial.print("[ALERT] Watch list loaded: ");
    Serial.println(watchCount);
}

void saveWatchList() {
    if (!sdReady) return;
    if (sdBusy) { needsSaveWatchList = true; return; }
    File f = SD.open("/watch.txt", FILE_WRITE);
    if (!f) { needsSaveWatchList = true; return; }
    for (int i = 0; i < watchCount; i++) {
        f.print(watchList[i].id);
        f.print(',');
        f.print(watchList[i].lat, 6);
        f.print(',');
        f.print(watchList[i].lon, 6);
        f.print(',');
        f.print((int)watchList[i].level);
        f.print(',');
        f.println((unsigned long)watchList[i].seen);
    }
    f.flush();
    f.close();
    needsSaveWatchList = false;
}

// Append-only alarm/suspicion log. Called only from the loop inside the softApLogIoOk() window.
void flushAlertLog() {
    if (pendingAlertLog.empty()) { needsFlushAlertLog = false; return; }
    if (!sdReady || sdBusy) return;
    const char* path = "/alerts.txt";
    // Size cap: a full log is rotated aside once, so the card does not fill up in long use.
    const uint32_t ALERT_LOG_MAX_BYTES = 200000UL;
    if (SD.exists(path)) {
        File chk = SD.open(path, FILE_READ);
        if (chk) {
            uint32_t sz = chk.size();
            chk.close();
            if (sz > ALERT_LOG_MAX_BYTES) {
                if (SD.exists("/alerts_prev.txt")) SD.remove("/alerts_prev.txt");
                SD.rename(path, "/alerts_prev.txt");
                Serial.println("[ALERT] /alerts.txt full -> /alerts_prev.txt");
            }
        }
    }
    bool fresh = !SD.exists(path);
    File f = SD.open(path, FILE_APPEND);
    if (!f) return;
    if (fresh) {
        f.println("EPOCH,EVENT,TYPE,MAC,NAME,LEVEL,REASON,RSSI,LAT,LON");
    }
    for (size_t i = 0; i < pendingAlertLog.size(); i++) {
        f.println(pendingAlertLog[i]);
        if ((i % 8) == 7) yield();
    }
    f.flush();
    f.close();
    Serial.print("[ALERT] Wrote ");
    Serial.print(pendingAlertLog.size());
    Serial.println(" event(s) to /alerts.txt");
    pendingAlertLog.clear();
    pendingAlertLog.shrink_to_fit();
    needsFlushAlertLog = false;
}

// NVS backup: the level survives even if the card is missing or a card write fails.
void saveAlertsToNVS() {
    String s;
    s.reserve(256);
    int n = 0;
    for (auto const& kv : persistedAlertLevel) {
        if (kv.second < 1 || n >= 10) continue;
        if (n) s += '|';
        s += kv.first;
        s += '=';
        s += String((int)kv.second);
        n++;
    }
    preferences.begin("afosca", false);
    preferences.putString("alerts", s);
    preferences.end();
    Serial.print("[ALERT] NVS backup: ");
    Serial.print(n);
    Serial.println(" device(s)");
}

void loadAlertsFromNVS() {
    preferences.begin("afosca", true);
    String s = preferences.getString("alerts", "");
    preferences.end();
    if (s.length() == 0) return;
    int start = 0;
    while (start < (int)s.length()) {
        int bar = s.indexOf('|', start);
        String item = (bar < 0) ? s.substring(start) : s.substring(start, bar);
        int eq = item.indexOf('=');
        if (eq > 0) {
            String mac = item.substring(0, eq);
            int lvl = item.substring(eq + 1).toInt();
            if (lvl >= 1 && lvl <= 3) noteAlertPersist(mac, (uint8_t)lvl);
        }
        if (bar < 0) break;
        start = bar + 1;
    }
    needsSaveAlertNvs = false;
    Serial.print("[ALERT] NVS restore: ");
    Serial.println(persistedAlertLevel.size());
}

// At boot: read from the card ONLY the rows where ALERT>0. The whole file is never loaded into RAM.
void loadAlertStatesFromSd() {
    if (!sdReady || sdBusy) return;
    const char* path = "/all_findings.txt";
    if (!SD.exists(path)) return;
    File f = SD.open(path, FILE_READ);
    if (!f) return;
    time_t nowU = getUnixTime();
    int scanned = 0;
    int found = 0;
    while (f.available() && scanned < 1600) {
        String line = f.readStringUntil('\n');
        line.trim();
        scanned++;
        if ((scanned % 25) == 0) yield();
        if (line.length() < 20) continue;
        if (line.startsWith("TYPE,")) continue;
        if (nthComma(line, 11) < 0) continue;   // old 8-column row: no ALERT field
        String lvlS = fieldAt(line, 7);
        if (lvlS.length() != 1) continue;
        int lvl = lvlS.toInt();
        if (lvl < 1 || lvl > 3) continue;
        String mac = fieldAt(line, 1);
        mac.toUpperCase();
        if (mac.length() < 12 || mac.length() > 17) continue;
        if (whitelistHit(mac)) continue;
        if (nowU) {
            unsigned long lastEp = strtoul(fieldAt(line, 6).c_str(), NULL, 10);
            if (lastEp >= (unsigned long)AFOSCA_MIN_VALID_EPOCH &&
                (time_t)(nowU - (time_t)lastEp) > AFOSCA_SEVEN_DAYS_SEC) continue;
        }
        noteAlertPersist(mac, (uint8_t)lvl);
        found++;
    }
    f.close();
    needsSaveAlertNvs = false;   // a boot read must not write NVS right away
    Serial.print("[ALERT] Restored from SD: ");
    Serial.print(found);
    Serial.print(" alert row(s), tracked=");
    Serial.println(persistedAlertLevel.size());
}

static int nthComma(const String& line, int n) {
    int pos = 0;
    for (int i = 0; i < n; i++) {
        int c = line.indexOf(',', pos);
        if (c < 0) return -1;
        pos = c + 1;
    }
    return pos;
}

static String fieldAt(const String& line, int index) {
    int start = (index == 0) ? 0 : nthComma(line, index);
    if (start < 0) return "";
    int end = line.indexOf(',', start);
    if (end < 0) return line.substring(start);
    return line.substring(start, end);
}

static void htmlPrintEpochAt(File& html, time_t ep, double lon) {
    if (ep < AFOSCA_MIN_VALID_EPOCH) {
        html.print('-');
        return;
    }
    int offH = (int)lround(lon / 15.0);
    if (offH > 14) offH = 14;
    if (offH < -12) offH = -12;
    time_t local = ep + (time_t)offH * 3600;
    struct tm t;
    gmtime_r(&local, &t);
    char buf[24];
    snprintf(buf, sizeof(buf), "%02d.%02d.%04d %02d:%02d:%02d",
             t.tm_mday, t.tm_mon + 1, t.tm_year + 1900, t.tm_hour, t.tm_min, t.tm_sec);
    html.print(buf);
}

static int parseReportPts(const String& coords, ReportPt* pts, int cap) {
    int n = 0;
    int start = 0;
    if (cap < 1 || coords.indexOf(':') < 0) return 0;
    while (start < (int)coords.length() && n < cap) {
        int bar = coords.indexOf('|', start);
        String one = (bar < 0) ? coords.substring(start) : coords.substring(start, bar);
        int colon = one.indexOf(':');
        int colon2 = (colon >= 0) ? one.indexOf(':', colon + 1) : -1;
        if (colon > 0) {
            pts[n].la = one.substring(0, colon).toFloat();
            pts[n].lo = ((colon2 > colon) ? one.substring(colon + 1, colon2) : one.substring(colon + 1)).toFloat();
            pts[n].ep = 0;
            if (colon2 > colon) {
                unsigned long v = strtoul(one.substring(colon2 + 1).c_str(), NULL, 10);
                if (v >= (unsigned long)AFOSCA_MIN_VALID_EPOCH) pts[n].ep = (time_t)v;
            }
            if (pts[n].la != 0.0f && pts[n].lo != 0.0f) n++;
        }
        if (bar < 0) break;
        start = bar + 1;
    }
    for (int i = 1; i < n; i++) {
        ReportPt key = pts[i];
        unsigned long kr = key.ep ? (unsigned long)key.ep : 0xFFFFFFFFUL;
        int j = i - 1;
        while (j >= 0) {
            unsigned long jr = pts[j].ep ? (unsigned long)pts[j].ep : 0xFFFFFFFFUL;
            if (jr <= kr) break;
            pts[j + 1] = pts[j];
            j--;
        }
        pts[j + 1] = key;
    }
    return n;
}

static void htmlPrintPointTimes(File& html, const String& coords) {
    ReportPt pts[40];
    int n = parseReportPts(coords, pts, 40);
    time_t first = 0, last = 0;
    float lon = 0;
    for (int i = 0; i < n; i++) {
        if (!pts[i].ep) continue;
        if (!first) { first = pts[i].ep; lon = pts[i].lo; }
        last = pts[i].ep;
        lon = pts[i].lo;
    }
    if (!first) { html.print('-'); return; }
    htmlPrintEpochAt(html, first, lon);
    if (last != first) {
        html.print(F(" → "));
        htmlPrintEpochAt(html, last, lon);
    }
    if (n > 1) {
        html.print(F(" · "));
        html.print(n);
        html.print(F(" points"));
    }
}

static void htmlPrintText(File& html, const String& s) {
    for (unsigned i = 0; i < s.length(); i++) {
        char c = s.charAt(i);
        if (c == '<') html.print(F("&lt;"));
        else if (c == '>') html.print(F("&gt;"));
        else if (c == '&') html.print(F("&amp;"));
        else html.print(c);
    }
}

static void htmlPrintCoords(File& html, const String& coords) {
    ReportPt pts[40];
    int n = parseReportPts(coords, pts, 40);
    if (n < 1) { html.print('-'); return; }
    int pick = n - 1;
    for (int i = n - 1; i >= 0; i--) {
        if (pts[i].ep) { pick = i; break; }
    }
    html.print(pts[pick].la, 6);
    html.print(F(", "));
    html.print(pts[pick].lo, 6);
}

static String reportMapsUrl(const String& coords) {
    if (coords.length() < 3) return "";
    if (coords.indexOf(':') < 0) {
        int comma = coords.indexOf(',');
        if (comma <= 0) return "";
        String url = F("https://www.google.com/maps?q=");
        url += coords.substring(0, comma);
        url += ',';
        url += coords.substring(comma + 1);
        return url;
    }
    ReportPt pts[40];
    int n = parseReportPts(coords, pts, 40);
    if (n < 1) return "";
    const int want = (n < 8) ? n : 8;
    String url = (want == 1) ? String(F("https://www.google.com/maps?q="))
                             : String(F("https://www.google.com/maps/dir/"));
    for (int i = 0; i < want; i++) {
        int ix = (want == 1) ? (n - 1) : (i * (n - 1)) / (want - 1);
        if (i) url += '/';
        url += String(pts[ix].la, 6);
        url += ',';
        url += String(pts[ix].lo, 6);
    }
    return url;
}

static void takeReportPoints(const String& coords, int alert, double* la, double* lo, uint8_t* lv, int& n) {
    if (n >= 40) return;
    ReportPt pts[40];
    int cnt = parseReportPts(coords, pts, 40);
    if (cnt < 1) return;
    const int want = (cnt < 4) ? cnt : 4;
    for (int i = 0; i < want && n < 40; i++) {
        int ix = (want == 1) ? (cnt - 1) : (i * (cnt - 1)) / (want - 1);
        la[n] = pts[ix].la;
        lo[n] = pts[ix].lo;
        lv[n] = (uint8_t)alert;
        n++;
    }
}

// One card line. Current file: TYPE,MAC,NAME,HIT,ENC,FIRST,LAST,ALERT,REASON,RSSI,LOC,lat:lon|...
// Older file: TYPE,MAC,NAME,HIT,ENC,FIRST,LAST,coords
static time_t reportEpochValue(const String& field) {
    if (field.length() < 10) return 0;
    char* end = NULL;
    unsigned long v = strtoul(field.c_str(), &end, 10);
    if (end == field.c_str() || v < (unsigned long)AFOSCA_MIN_VALID_EPOCH) return 0;
    return (time_t)v;
}

static bool parseFindingsReportLine(const String& line, int& alert, int& rssi, time_t& firstEp, time_t& lastEp,
                                     String& type, String& id, String& name, String& reason,
                                     String& loc, String& coords) {
    alert = 0;
    rssi = 0;
    firstEp = 0;
    lastEp = 0;
    type = "";
    id = "";
    name = "";
    reason = "log";
    loc = "";
    coords = "";
    if (line.length() < 12 || line.startsWith("TYPE,")) return false;
    bool typeFirst = line.startsWith("BLE,") || line.startsWith("WiFi,") || line.startsWith("Unknown,");
    if (typeFirst) {
        if (nthComma(line, 6) < 0) return false;
        type = fieldAt(line, 0);
        id = fieldAt(line, 1);
        name = fieldAt(line, 2);
        firstEp = reportEpochValue(fieldAt(line, 5));
        lastEp = reportEpochValue(fieldAt(line, 6));
        int restAt = nthComma(line, 7);
        String rest = (restAt < 0) ? "" : line.substring(restAt);
        int tag = rest.indexOf(",FIX,");
        if (tag < 0) tag = rest.indexOf(",LAST,");
        if (tag < 0) tag = rest.indexOf(",NONE,");
        if (tag >= 0) {
            alert = rest.substring(0, rest.indexOf(',')).toInt();
            reason = fieldAt(line, 8);
            if (reason.length() == 0) reason = "log";
            rssi = fieldAt(line, 9).toInt();
            loc = fieldAt(line, 10);
            int skip = (rest.substring(tag, tag + 5) == ",FIX,") ? 5 : 6;
            coords = rest.substring(tag + skip);
        } else {
            coords = rest;
        }
    } else {
        id = fieldAt(line, 0);
        type = fieldAt(line, 1);
        name = fieldAt(line, 2);
        lastEp = reportEpochValue(fieldAt(line, 3));
        firstEp = reportEpochValue(fieldAt(line, 9));
        if (nthComma(line, 18) >= 0) coords = fieldAt(line, 18);
    }
    if (id.length() < 12 || id.length() > 17) return false;
    return true;
}

static bool reportAgeOk(time_t lastEp, time_t nowU) {
    if (!nowU || lastEp < AFOSCA_MIN_VALID_EPOCH) return true;
    return (time_t)(nowU - lastEp) <= AFOSCA_SEVEN_DAYS_SEC;
}

static int appendReportPass(File& html, File& links, int pass, int rows, unsigned long t0, time_t nowU,
                            double* pla, double* plo, uint8_t* plv, int& pn, bool& cut) {
    if (rows >= 1600 || cut) return rows;
    File in = SD.open("/all_findings.txt", FILE_READ);
    if (!in) return rows;
    int lineNo = 0;
    while (in.available() && rows < 1600) {
        if (millis() - t0 >= 1200UL || WiFi.softAPgetStationNum() > 0) { cut = true; break; }
        String line = in.readStringUntil('\n');
        line.trim();
        lineNo++;
        if (lineNo == 1 && line.startsWith("TYPE,")) continue;
        int alert = 0, rssi = 0;
        time_t firstEp = 0, lastEp = 0;
        String type, id, name, reason, loc, coords;
        if (!parseFindingsReportLine(line, alert, rssi, firstEp, lastEp, type, id, name, reason, loc, coords)) continue;
        if (!reportAgeOk(lastEp, nowU)) continue;
        bool take = false;
        if (pass < 0) take = true;
        else if (pass == 3) take = alert >= 3;
        else if (pass == 2) take = (alert == 2);
        else if (pass == 1) take = (alert == 1);
        else take = (alert < 1);
        if (!take) continue;
        String mapUrl = reportMapsUrl(coords);
        html.print(F("<tr><td class='a"));
        html.print(alert);
        if (reason == "own") html.print(F(" own"));
        html.print(F("'>"));
        html.print(alert);
        html.print(F("</td><td>"));
        htmlPrintText(html, reason);
        html.print(F("</td><td>"));
        htmlPrintPointTimes(html, coords);
        html.print(F("</td><td>"));
        htmlPrintText(html, type);
        html.print(F("</td><td>"));
        htmlPrintText(html, id);
        html.print(F("</td><td>"));
        htmlPrintText(html, name);
        html.print(F("</td><td>"));
        html.print(rssi);
        if (loc == "LAST") html.print(F(" last"));
        html.print(F("</td><td>"));
        htmlPrintCoords(html, coords);
        if (loc == "LAST") html.print(F(" last"));
        html.print(F("</td><td>"));
        if (mapUrl.length() > 0) {
            html.print(F("<a href='"));
            html.print(mapUrl);
            html.print(F("'>Google Maps</a>"));
            if (links) {
                links.print(id);
                links.print(F(" | "));
                links.print(reason);
                links.print(F(" | "));
                links.println(mapUrl);
            }
        } else html.print('-');
        html.println(F("</td></tr>"));
        takeReportPoints(coords, alert, pla, plo, plv, pn);
        rows++;
        yield();
    }
    in.close();
    return rows;
}

void writeEventPage() {
    if (!sdReady || sdBusy) return;
    if (WiFi.softAPgetStationNum() > 0) {
        needsEventPage = true;
        return;
    }
    if (ESP.getFreeHeap() < 36000UL || ESP.getMaxAllocHeap() < 10000UL) {
        needsEventPage = true;
        return;
    }
    sdBusy = true;
    sdBusyStartTime = millis();
    File html = SD.open("/AFOSCA_report.html", FILE_WRITE);
    File links = SD.open("/AFOSCA_maps.txt", FILE_WRITE);
    if (!html) {
        if (links) links.close();
        sdBusy = false;
        return;
    }
    html.println(F("<!DOCTYPE html><html><head><meta charset='UTF-8'><title>AFOSCA</title>"));
    html.println(F("<style>body{font-family:sans-serif;background:#111;color:#eee;padding:12px}a{color:#4fc3f7}"));
    html.println(F("table{border-collapse:collapse;width:100%;max-width:1100px}td,th{border:1px solid #333;padding:6px;text-align:left}"));
    html.println(F(".a1{color:#ffc107}.a2{color:#ff9800}.a3{color:#ff8a80;font-weight:bold}.own{color:#90caf9}</style></head><body>"));
    html.println(F("<h1>AFOSCA events</h1><p>all_findings.txt on the card, 7 days. Time is the first and last point, location is the latest. Google Maps opens in the browser.</p>"));
    html.println(F("<p>All tracks on one map: <a href='AFOSCA_track.kml'>AFOSCA_track.kml</a>"
                   " - open in Google Earth or import into Google My Maps. Alarms: <a href='alerts.txt'>alerts.txt</a></p>"));
    html.println(F("<canvas id='c' width='360' height='220' style='background:#000;max-width:100%'></canvas>"));
    html.println(F("<table><tr><th>Level</th><th>Reason</th><th>First &rarr; last</th><th>Type</th><th>Identifier</th><th>Name</th><th>RSSI</th><th>Last place</th><th>Map</th></tr>"));
    if (links) links.println(F("# AFOSCA Google Maps"));
    double pla[40];
    double plo[40];
    uint8_t plv[40];
    int pn = 0;
    int rows = 0;
    bool cut = false;
    unsigned long t0 = millis();
    time_t nowU = getUnixTime();
    if (SD.exists("/all_findings.txt")) {
        rows = appendReportPass(html, links, -1, rows, t0, nowU, pla, plo, plv, pn, cut);
    }
    html.println(F("</table>"));
    html.println(F("<script>var p=[];"));
    for (int i = 0; i < pn; i++) {
        html.print(F("p.push(["));
        html.print(pla[i], 5);
        html.print(',');
        html.print(plo[i], 5);
        html.print(',');
        html.print((int)plv[i]);
        html.println(F("]);"));
    }
    html.println(F("</script>"));
    html.print(F("<p>Rows: "));
    html.print(rows);
    if (cut) html.print(F(" (page truncated, the card may hold more)"));
    html.println(F("</p><script>"));
    html.println(F("var c=document.getElementById('c');if(c&&p.length){var x=c.getContext('2d');var minLa=p[0][0],maxLa=p[0][0],minLo=p[0][1],maxLo=p[0][1];"));
    html.println(F("for(var i=0;i<p.length;i++){minLa=Math.min(minLa,p[i][0]);maxLa=Math.max(maxLa,p[i][0]);minLo=Math.min(minLo,p[i][1]);maxLo=Math.max(maxLo,p[i][1]);}"));
    html.println(F("var dLa=Math.max(maxLa-minLa,0.0002),dLo=Math.max(maxLo-minLo,0.0002);"));
    html.println(F("for(var i=0;i<p.length;i++){var X=12+(p[i][1]-minLo)/dLo*(c.width-24);var Y=c.height-12-(p[i][0]-minLa)/dLa*(c.height-24);"));
    html.println(F("x.fillStyle=p[i][2]>=3?'#ff5252':(p[i][2]>=1?'#ffb74d':'#4fc3f7');x.beginPath();x.arc(X,Y,4,0,6.28);x.fill();}}"));
    html.println(F("</script></body></html>"));
    html.flush();
    html.close();
    if (links) { links.flush(); links.close(); }
    sdBusy = false;
    Serial.println("[REPORT] /AFOSCA_report.html + /AFOSCA_maps.txt");
}

// One file that holds every track: Google Earth opens it directly, Google My Maps imports it.
// Same budget and abort as the report page - no long SD lock over the join window.
static void kmlPrintEscaped(File& f, const String& s) {
    for (unsigned i = 0; i < s.length(); i++) {
        char c = s.charAt(i);
        if (c == '&') f.print(F("&amp;"));
        else if (c == '<') f.print(F("&lt;"));
        else if (c == '>') f.print(F("&gt;"));
        else if (c < 32) f.print(' ');
        else f.print(c);
    }
}

void writeKmlFile() {
    if (!sdReady || sdBusy) return;
    if (WiFi.softAPgetStationNum() > 0) { needsKmlFile = true; return; }
    if (ESP.getFreeHeap() < 36000UL || ESP.getMaxAllocHeap() < 10000UL) { needsKmlFile = true; return; }
    if (!SD.exists("/all_findings.txt")) { needsKmlFile = false; return; }
    File in = SD.open("/all_findings.txt", FILE_READ);
    if (!in) return;
    sdBusy = true;
    sdBusyStartTime = millis();
    File kml = SD.open("/AFOSCA_track.kml", FILE_WRITE);
    if (!kml) {
        in.close();
        sdBusy = false;
        return;
    }
    kml.println(F("<?xml version='1.0' encoding='UTF-8'?>"));
    kml.println(F("<kml xmlns='http://www.opengis.net/kml/2.2'><Document><name>AFOSCA</name>"));
    // KML colour is aabbggrr
    kml.println(F("<Style id='a0'><LineStyle><color>fff7c34f</color><width>3</width></LineStyle>"
                  "<IconStyle><color>fff7c34f</color></IconStyle></Style>"));
    kml.println(F("<Style id='a1'><LineStyle><color>ff0098ff</color><width>4</width></LineStyle>"
                  "<IconStyle><color>ff0098ff</color></IconStyle></Style>"));
    kml.println(F("<Style id='a3'><LineStyle><color>ff0000ff</color><width>5</width></LineStyle>"
                  "<IconStyle><color>ff0000ff</color></IconStyle></Style>"));
    unsigned long t0 = millis();
    time_t nowU = getUnixTime();
    int placemarks = 0;
    int lineNo = 0;
    bool cut = false;
    while (in.available() && placemarks < 400) {
        if (millis() - t0 >= 1200UL || WiFi.softAPgetStationNum() > 0) { cut = true; break; }
        String line = in.readStringUntil('\n');
        line.trim();
        lineNo++;
        if (lineNo == 1 && line.startsWith("TYPE,")) continue;
        int alert = 0, rssi = 0;
        time_t firstEp = 0, lastEp = 0;
        String type, id, name, reason, loc, coords;
        if (!parseFindingsReportLine(line, alert, rssi, firstEp, lastEp, type, id, name, reason, loc, coords)) continue;
        if (!reportAgeOk(lastEp, nowU)) continue;
        std::vector<std::pair<double, double>> pts;
        std::vector<time_t> when;
        parseEncounterCoords(coords, pts, &when);
        if (pts.empty()) continue;
        kml.print(F("<Placemark><name>"));
        kmlPrintEscaped(kml, name.length() ? name : String("Unknown"));
        kml.print(F(" ("));
        kmlPrintEscaped(kml, id);
        kml.print(F(")</name><description>"));
        kmlPrintEscaped(kml, type);
        kml.print(F(" level "));
        kml.print(alert);
        kml.print(' ');
        kmlPrintEscaped(kml, reason);
        kml.print(F(" RSSI "));
        kml.print(rssi);
        kml.print(F("</description><styleUrl>#a"));
        kml.print(alert >= 3 ? 3 : (alert >= 1 ? 1 : 0));
        kml.print(F("</styleUrl>"));
        if (pts.size() == 1) {
            kml.print(F("<Point><coordinates>"));
            kml.print(pts[0].second, 6);
            kml.print(',');
            kml.print(pts[0].first, 6);
            kml.print(F(",0</coordinates></Point>"));
        } else {
            kml.print(F("<LineString><tessellate>1</tessellate><coordinates>"));
            for (size_t i = 0; i < pts.size(); i++) {
                if (i) kml.print(' ');
                kml.print(pts[i].second, 6);
                kml.print(',');
                kml.print(pts[i].first, 6);
                kml.print(F(",0"));
            }
            kml.print(F("</coordinates></LineString>"));
        }
        kml.println(F("</Placemark>"));
        placemarks++;
        yield();
    }
    in.close();
    kml.println(F("</Document></kml>"));
    kml.flush();
    kml.close();
    sdBusy = false;
    needsKmlFile = cut;   // aborted -> try again in the next window
    Serial.print("[KML] /AFOSCA_track.kml placemarks=");
    Serial.print(placemarks);
    if (cut) Serial.print(" (truncated)");
    Serial.println();
}

void writeFindingsReportToSd() {
    if (!sdReady || safeShutdownRequested) return;
    if (sdBusy) return;
    sdBusy = true;
    sdBusyStartTime = millis();

    File html = SD.open("/AFOSCA_report.html", FILE_WRITE);
    if (!html) {
        Serial.println("[REPORT] Failed to open AFOSCA_report.html");
        sdBusy = false;
        return;
    }
    File links = SD.open("/AFOSCA_maps.txt", FILE_WRITE);

    html.println(F("<!DOCTYPE html><html><head><meta charset='UTF-8'>"));
    html.println(F("<title>AFOSCA Findings Report</title>"));
    html.println(F("<style>body{font-family:sans-serif;background:#111;color:#eee;padding:16px}"));
    html.println(F("a{color:#4fc3f7}table{border-collapse:collapse;width:100%;max-width:1100px}"));
    html.println(F("th,td{border:1px solid #333;padding:8px;text-align:left}th{background:#222}"));
    html.println(F(".l5,.l6,.l7{color:#ff8a80;font-weight:bold}.meta{color:#888;margin-bottom:12px}</style></head><body>"));
    html.println(F("<h1>AFOSCA Findings Report</h1>"));
    html.println(F("<p class='meta'>Open this file on a PC (double-click). Click <b>Google Maps</b> — opens in browser. Also see AFOSCA_maps.txt for raw URLs.</p>"));
    html.print(F("<p class='meta'>Devices in RAM: "));
    html.print(potentialFollowers.size());
    html.println(F("</p><table><tr><th>Level</th><th>Type</th><th>MAC</th><th>Name</th><th>Hits</th><th>Enc</th><th>Map (PC)</th></tr>"));

    if (links) {
        links.println(F("# AFOSCA Google Maps links — paste into browser on PC"));
    }

    int mapped = 0;
    int rows = 0;
    for (const auto& pair : potentialFollowers) {
        const String& id = pair.first;
        const TrackingInfo& info = pair.second;
        if (whitelistHit(id)) continue;
        if (info.isRouter || knownRouters.count(id) > 0) continue;

        int level = getPersistenceLevel(info.persistenceScore);
        bool hasGps = (info.encounterCoordinates.size() > 0) ||
                      (info.lastLat != 0.0 && info.lastLon != 0.0) ||
                      (info.encounterLat != 0.0 && info.encounterLon != 0.0);
        if (level < 3 && !hasGps && info.encounterCount < 2) continue;
        if (rows >= 80) break;

        String name = (info.type == "BLE") ? resolveBleDisplayName(info, id)
                                          : (info.name.length() ? info.name : "Unnamed");
        String mapUrl = generateGoogleMapsUrl(info, id, name, (level >= 5) ? level : 5);

        html.print(F("<tr><td class='l"));
        html.print(level);
        html.print(F("'>"));
        html.print(level);
        html.print(F("</td><td>"));
        html.print(info.type);
        html.print(F("</td><td>"));
        html.print(id);
        html.print(F("</td><td>"));
        html.print(sanitizeCsvField(name));
        html.print(F("</td><td>"));
        html.print(info.hitCount);
        html.print(F("</td><td>"));
        html.print(info.encounterCount);
        html.print(F("</td><td>"));
        if (mapUrl.length() > 0) {
            html.print(F("<a href='"));
            html.print(mapUrl);
            html.print(F("' target='_blank' rel='noopener'>Google Maps</a>"));
            mapped++;
            if (links) {
                links.print(id);
                links.print(F(" | L"));
                links.print(level);
                links.print(F(" | "));
                links.print(sanitizeCsvField(name));
                links.print(F(" | "));
                links.println(mapUrl);
            }
        } else {
            html.print(F("-"));
        }
        html.println(F("</td></tr>"));
        rows++;
        if ((rows & 7) == 0) yield();
    }

    html.println(F("</table>"));
    html.print(F("<p class='meta'>Rows: "));
    html.print(rows);
    html.print(F(" · Map links: "));
    html.print(mapped);
    html.println(F("</p></body></html>"));
    html.flush();
    html.close();
    if (links) {
        links.flush();
        links.close();
    }
    sdBusy = false;
    Serial.print("[REPORT] Wrote /AFOSCA_report.html (");
    Serial.print(rows);
    Serial.print(" rows, ");
    Serial.print(mapped);
    Serial.println(" maps)");
}

void loadAllFindings() {
    if (!sdReady) return;
    if (sdBusy) {
        Serial.println("loadAllFindings: SD busy, skipping");
        return;
    }
    sdBusy = true;  // Lock SD during load
    sdBusyStartTime = millis();
    
    const char* path = "/all_findings.txt";
    if (!SD.exists(path)) {
        sdBusy = false;
        return;  // No findings file exists yet
    }
    
    File f = SD.open(path, FILE_READ);
    if (!f) {
        Serial.println("[SD] ERROR: Failed to open findings file for reading");
        sdFailCount++;
        if (sdFailCount >= SD_FAIL_THRESHOLD) {
            Serial.println("[SD] Too many load failures - marking SD as not ready");
            sdReady = false;
            sdFailCount = 0;
        }
        sdBusy = false;
        return;
    }
    
    // Skip header line
    if (f.available()) {
        f.readStringUntil('\n');
    }
    
    int loaded = 0;
    unsigned long nowMs = millis();
    time_t nowU = getUnixTime();
    
    while (f.available() && loaded < MAX_FINDINGS_TO_LOAD) {
        String line = f.readStringUntil('\n');
        line.trim();
        if (line.length() < 12) continue;
        
        // Parse CSV: TYPE,MAC,NAME,HIT_COUNT,ENC_COUNT,FIRST_SEEN,LAST_SEEN,ENCOUNTER_COORDS
        // CRITICAL: Field 8 (ENCOUNTER_COORDS) may contain commas (old: lat,lon) or semicolons (new: lat;lon)
        // So we CANNOT count all commas - parse first 7 comma-separated fields, rest = field 8
        
        // Detect format: new format starts with TYPE (BLE/WiFi/Unknown), old starts with MAC
        // Quick check: does first field look like a MAC address? (contains ':')
        int firstComma = line.indexOf(',');
        if (firstComma < 0) continue;
        String firstField = line.substring(0, firstComma);
        bool isNewFormat = (firstField == "BLE" || firstField == "WiFi" || firstField == "Unknown");
        
        String fields[19];
        int fieldCount = 0;
        int pos = 0;
        
        if (isNewFormat) {
            // New format: parse exactly 7 commas, everything after 7th comma = encounter coords (field 8)
            for (int i = 0; i < 7; i++) {
                int nextComma = line.indexOf(',', pos);
                if (nextComma == -1) {
                    fields[i] = line.substring(pos);
                    fieldCount = i + 1;
                    break;
                }
                fields[i] = line.substring(pos, nextComma);
                pos = nextComma + 1;
                fieldCount = i + 1;
            }
            // Field 8: everything remaining (may contain commas in old coord format)
            if (pos < (int)line.length()) {
                fields[7] = line.substring(pos);
                fieldCount = 8;
            }
            // Require at least 7 fields (TYPE,MAC,NAME,HIT,ENC,FIRST,LAST) for valid new format
            if (fieldCount < 7) {
                Serial.print("[LOAD] Skipping malformed new-format line (");
                Serial.print(fieldCount);
                Serial.println(" fields)");
                continue;
            }
        } else {
            // Old format: MAC,TYPE,NAME,... (19 fields, no embedded commas)
            for (int i = 0; i < 19; i++) {
                int nextComma = line.indexOf(',', pos);
                if (nextComma == -1) {
                    fields[i] = line.substring(pos);
                    fieldCount = i + 1;
                    break;
                }
                fields[i] = line.substring(pos, nextComma);
                pos = nextComma + 1;
                fieldCount = i + 1;
            }
        }
        
        String mac, type, name;
        unsigned long firstSeenRaw = 0, lastSeenRaw = 0;
        int hitCount = 0, encounterCount = 0;
        String encounterCoords = "";
        
        if (isNewFormat) {
            type = fields[0];
            mac = fields[1];
            name = fields[2];
            hitCount = (fields[3].length() > 0) ? fields[3].toInt() : 0;
            encounterCount = (fields[4].length() > 0) ? fields[4].toInt() : 0;
            firstSeenRaw = (fields[5].length() > 0) ? strtoul(fields[5].c_str(), NULL, 10) : 0;
            lastSeenRaw = (fields[6].length() > 0) ? strtoul(fields[6].c_str(), NULL, 10) : 0;
            encounterCoords = (fields[7].length() > 0) ? fields[7] : "";
        } else {
            mac = fields[0];
            type = fields[1];
            name = fields[2];
            lastSeenRaw = (fields[3].length() > 0) ? strtoul(fields[3].c_str(), NULL, 10) : 0;
            firstSeenRaw = (fields[9].length() > 0) ? strtoul(fields[9].c_str(), NULL, 10) : 0;
            hitCount = (fields[10].length() > 0) ? fields[10].toInt() : 0;
            encounterCount = (fields[11].length() > 0) ? fields[11].toInt() : 0;
            encounterCoords = (fields[18].length() > 0) ? fields[18] : "";
        }
        
        // Validate MAC address format (must be 17 chars: XX:XX:XX:XX:XX:XX or 12 chars: XXXXXXXXXXXX)
        if (mac.length() < 12 || mac.length() > 17) continue;
        
        // Basic MAC format validation (should contain only hex chars and colons/dashes)
        bool validMac = true;
        String macCheck = mac;
        macCheck.toUpperCase();
        for (int j = 0; j < macCheck.length(); j++) {
            char c = macCheck.charAt(j);
            if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || c == ':' || c == '-')) {
                validMac = false;
                break;
            }
        }
        if (!validMac) continue;
        
        mac.toUpperCase();
        
        time_t lastEp = 0, firstEp = 0;
        if (lastSeenRaw >= (unsigned long)AFOSCA_MIN_VALID_EPOCH) lastEp = (time_t)lastSeenRaw;
        if (firstSeenRaw >= (unsigned long)AFOSCA_MIN_VALID_EPOCH) firstEp = (time_t)firstSeenRaw;
        
        if (nowU && lastEp >= AFOSCA_MIN_VALID_EPOCH) {
            if ((time_t)(nowU - lastEp) > AFOSCA_SEVEN_DAYS_SEC) {
                continue;
            }
        }
        
        if (potentialFollowers.count(mac) > 0) {
            auto& existing = potentialFollowers[mac];
            if (lastEp > existing.lastSeenEpoch) {
                existing.lastSeenEpoch = lastEp;
            }
            if (firstEp > 0 && (existing.firstSeenEpoch == 0 || firstEp < existing.firstSeenEpoch)) {
                existing.firstSeenEpoch = firstEp;
            }
            if (encounterCount > existing.encounterCount) {
                existing.encounterCount = encounterCount;
            }
            if (hitCount > existing.hitCount) {
                existing.hitCount = hitCount;
            }
            if (encounterCoords.length() > 0 && existing.encounterCoordinates.empty()) {
                parseEncounterCoords(encounterCoords, existing.encounterCoordinates, &existing.encounterWhen);
            }
            loaded++;
            continue;
        }
        
        TrackingInfo info;
        info.type = type.length() > 0 ? type : "Unknown";
        info.name = name.length() > 0 && name != "Unknown" ? name : "";
        info.lastSeen = nowMs;
        info.firstSeen = nowMs;
        info.lastSeenEpoch = lastEp;
        info.firstSeenEpoch = firstEp > 0 ? firstEp : lastEp;
        info.hitCount = hitCount > 0 ? hitCount : 1;
        info.encounterCount = encounterCount > 0 ? encounterCount : 1;
        info.needsSave = false;
        info.lastRSSI = -100;
        info.lastLat = 0.0;
        info.lastLon = 0.0;
        info.totalDist = 0.0;
        info.isRouter = false;
        info.lastEncounterStart = nowMs;
        info.lastEncounterEnd = 0;
        info.encounterLat = 0.0;
        info.encounterLon = 0.0;
        info.minRSSI = -100;
        info.maxRSSI = -100;
        
        parseEncounterCoords(encounterCoords, info.encounterCoordinates, &info.encounterWhen);
        if (!info.encounterCoordinates.empty()) {
            info.lastLat = info.encounterCoordinates.back().first;
            info.lastLon = info.encounterCoordinates.back().second;
            info.encounterLat = info.lastLat;
            info.encounterLon = info.lastLon;
        }
        
        potentialFollowers[mac] = info;
        
        // Add to appropriate lists if needed
        if (info.isRouter) {
            knownRouters.insert(mac);
        }
        
        loaded++;
    }
    
    f.close();
    sdBusy = false;  // Release SD lock after load
    
    if (loaded > 0) {
        Serial.print("Loaded ");
        Serial.print(loaded);
        Serial.print(" findings from SD card");
        if (loaded >= MAX_FINDINGS_TO_LOAD) {
            Serial.print(" (limited to ");
            Serial.print(MAX_FINDINGS_TO_LOAD);
            Serial.print(" for memory safety)");
        }
        Serial.println();
    }
}

static int sdOuiEntryCmp(const void* a, const void* b) {
    uint32_t oa = ((const SdOuiEntry*)a)->oui;
    uint32_t ob = ((const SdOuiEntry*)b)->oui;
    if (oa < ob) return -1;
    if (oa > ob) return 1;
    return 0;
}

static const char* sdOuiLookup24(uint32_t oui24) {
    if (sdOuiCount <= 0) return nullptr;
    int lo = 0, hi = sdOuiCount - 1;
    while (lo <= hi) {
        int mid = lo + ((hi - lo) >> 1);
        uint32_t v = sdOuiTable[mid].oui;
        if (v == oui24) return sdOuiTable[mid].name;
        if (v < oui24) lo = mid + 1;
        else hi = mid - 1;
    }
    return nullptr;
}

// Parse Wireshark manuf / AFOSCA OUI token → 24-bit OUI. Skips /28 and /36 blocks.
static bool sdOuiParseToken24(const char* tok, uint32_t& out) {
    if (!tok || !tok[0]) return false;
    int bits = 24;
    const char* slash = strchr(tok, '/');
    char ouiBuf[24];
    size_t n = slash ? (size_t)(slash - tok) : strlen(tok);
    if (n == 0 || n >= sizeof(ouiBuf)) return false;
    memcpy(ouiBuf, tok, n);
    ouiBuf[n] = '\0';
    if (slash && slash[1]) {
        bits = atoi(slash + 1);
        if (bits != 24) return false;  // only classic 24-bit OUI in RAM table
    }
    // Strip separators into 6 hex digits
    char hex6[7];
    int hi = 0;
    for (size_t i = 0; ouiBuf[i] && hi < 6; i++) {
        char c = ouiBuf[i];
        if (c == ':' || c == '-' || c == '.') continue;
        if (c >= 'a' && c <= 'f') c = (char)(c - 'a' + 'A');
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))) return false;
        hex6[hi++] = c;
    }
    if (hi != 6) return false;
    hex6[6] = '\0';
    out = (uint32_t)strtoul(hex6, nullptr, 16);
    (void)bits;
    return true;
}

// Boot / remount only. Cap entries + file size so SoftAP heap stays intact.
void loadSdOuiOverrides() {
    sdOuiCount = 0;
    if (!sdReady || sdBusy) return;
    if (WiFi.softAPgetStationNum() > 0) {
        Serial.println("[OUI] Skip SD load — SoftAP client connected");
        return;
    }

    // Only tiny overrides — never probe _manuf.txt (size check still, but avoid open attempts).
    static const char* paths[] = {
        "/oui_overrides.txt"
    };

    const char* usedPath = nullptr;
    File f;
    sdBusy = true;
    sdBusyStartTime = millis();
    for (size_t i = 0; i < sizeof(paths) / sizeof(paths[0]); i++) {
        if (!SD.exists(paths[i])) continue;
        f = SD.open(paths[i], FILE_READ);
        if (!f) continue;
        size_t sz = f.size();
        if (sz > SD_OUI_MAX_FILE_BYTES) {
            Serial.printf("[OUI] %s is %u bytes (max %u) — skip. Use small /oui_overrides.txt; OuiTable.h covers flash subset. Full _manuf.txt (~2.6MB) is not SoftAP-safe.\n",
                          paths[i], (unsigned)sz, (unsigned)SD_OUI_MAX_FILE_BYTES);
            f.close();
            continue;
        }
        usedPath = paths[i];
        break;
    }
    if (!usedPath || !f) {
        sdBusy = false;
        Serial.println("[OUI] No small SD OUI file — flash OuiTable.h only");
        return;
    }

    char line[160];
    int loaded = 0;
    unsigned long t0 = millis();
    while (f.available() && loaded < SD_OUI_MAX_ENTRIES) {
        if (millis() - t0 > 4000) {
            Serial.println("[OUI] SD load time budget hit — stopping");
            break;
        }
        size_t len = 0;
        while (f.available() && len + 1 < sizeof(line)) {
            char c = (char)f.read();
            if (c == '\n') break;
            if (c == '\r') continue;
            line[len++] = c;
        }
        line[len] = '\0';
        // trim
        while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) line[--len] = '\0';
        char* p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '\0' || *p == '#') continue;

        char* sep = p;
        while (*sep && *sep != ' ' && *sep != '\t' && *sep != ',') sep++;
        if (*sep == '\0') continue;
        char sepCh = *sep;
        *sep = '\0';
        char* nameStart = sep + 1;
        while (*nameStart == ' ' || *nameStart == '\t' || *nameStart == ',') nameStart++;
        if (*nameStart == '\0') {
            *sep = sepCh;
            continue;
        }

        uint32_t oui24 = 0;
        if (!sdOuiParseToken24(p, oui24)) {
            *sep = sepCh;
            continue;
        }

        // Short name = first token; Wireshark also has full name after — keep short.
        char shortName[SD_OUI_NAME_LEN];
        size_t ni = 0;
        while (nameStart[ni] && nameStart[ni] != ' ' && nameStart[ni] != '\t' && ni + 1 < sizeof(shortName)) {
            shortName[ni] = nameStart[ni];
            ni++;
        }
        shortName[ni] = '\0';
        if (ni == 0) {
            *sep = sepCh;
            continue;
        }

        // Dedup linear (table still small while loading)
        bool dup = false;
        for (int i = 0; i < loaded; i++) {
            if (sdOuiTable[i].oui == oui24) { dup = true; break; }
        }
        if (dup) {
            *sep = sepCh;
            continue;
        }

        sdOuiTable[loaded].oui = oui24;
        strncpy(sdOuiTable[loaded].name, shortName, SD_OUI_NAME_LEN - 1);
        sdOuiTable[loaded].name[SD_OUI_NAME_LEN - 1] = '\0';
        loaded++;
        if ((loaded & 0x1F) == 0) yield();
        *sep = sepCh;
    }
    f.close();
    sdBusy = false;
    sdOuiCount = loaded;
    if (sdOuiCount > 1) {
        qsort(sdOuiTable, (size_t)sdOuiCount, sizeof(SdOuiEntry), sdOuiEntryCmp);
    }
    Serial.printf("[OUI] Loaded %d SD override(s) from %s (RAM lookup; SoftAP-safe)\n",
                  sdOuiCount, usedPath);
}

String getManufacturerInternal(const String& mac) {
    // Random/private BLE MACs have fake OUIs — never invent a vendor from them
    if (isRandomized(mac)) return "";

    String oui = mac.substring(0, 8);
    oui.toUpperCase();

    // 0) SD overrides (boot-loaded fixed table) — before hardcoded / flash
    {
        uint32_t oui24 = 0;
        if (ouiParseMac24(mac, oui24)) {
            const char* sdn = sdOuiLookup24(oui24);
            if (sdn && sdn[0]) return String(sdn);
        }
    }
    
    // Most common phone manufacturers - only most common OUIs
    // Apple (iPhone, iPad) - most common OUIs
    if (oui.startsWith("AC:DE:48") || oui.startsWith("D0:03:DF") || oui.startsWith("F0:DB:E2") || 
        oui.startsWith("00:23:DF") || oui.startsWith("00:25:00") || oui.startsWith("00:03:93") ||
        oui.startsWith("00:05:02") || oui.startsWith("00:0A:95") || oui.startsWith("00:0D:93") ||
        oui.startsWith("FC:FB:FB")) return "Apple";
    // Samsung (most common OUIs)
    if (oui.startsWith("00:1C:43") || oui.startsWith("28:F0:76") || oui.startsWith("F8:04:2E") ||
        oui.startsWith("CC:F9:E8") || oui.startsWith("00:00:F0") || oui.startsWith("00:07:AB") ||
        oui.startsWith("00:12:47") || oui.startsWith("38:E0:8E") || oui.startsWith("8C:71:F8")) return "Samsung";
    // Huawei (most common OUIs)
    if (oui.startsWith("00:0C:E7") || oui.startsWith("8C:BE:BE") || oui.startsWith("D8:49:0B") ||
        oui.startsWith("A4:50:46") || oui.startsWith("00:E0:FC") || oui.startsWith("24:DF:6A") ||
        oui.startsWith("34:2E:B4") || oui.startsWith("80:38:BC") || oui.startsWith("A4:A4:6B") ||
        oui.startsWith("88:40:3B")) return "HUAWEI TECHNOLOGIES CO.,LTD";
    // Nokia (most common OUIs)
    if (oui.startsWith("D4:12:43") || oui.startsWith("AC:9B:0A") || oui.startsWith("F0:EE:10")) return "Nokia";
    // OnePlus / Oppo (most common OUIs)
    if (oui.startsWith("F4:8B:32") || oui.startsWith("A0:75:91") || oui.startsWith("E4:50:EB") ||
        oui.startsWith("64:A2:F9") || oui.startsWith("50:8F:4C") || oui.startsWith("7C:46:85") ||
        oui.startsWith("98:ED:5C")) return "OnePlus/Oppo";
    // Xiaomi (most common OUIs)
    if (oui.startsWith("34:CE:00") || oui.startsWith("C0:EE:FB") || oui.startsWith("DC:66:72") ||
        oui.startsWith("64:B4:73") || oui.startsWith("18:59:36") || oui.startsWith("28:6C:07") ||
        oui.startsWith("64:CC:2E") || oui.startsWith("AC:F7:F3")) return "Xiaomi";
    
    // Google (Pixel phones)
    if (oui.startsWith("3C:5A:B4") || oui.startsWith("D8:EB:46") || oui.startsWith("F4:F5:D8")) return "Google";
    
    // Sony (Xperia phones)
    if (oui.startsWith("00:01:4A") || oui.startsWith("00:0A:D9") || oui.startsWith("00:1E:45") ||
        oui.startsWith("F8:E0:79")) return "Sony";
    
    // TP-Link (common router/access point manufacturer)
    if (oui.startsWith("E4:FA:C4") || oui.startsWith("00:27:19") || oui.startsWith("50:C7:BF") ||
        oui.startsWith("F4:EC:38") || oui.startsWith("C8:3A:35") || oui.startsWith("A0:F3:C1")) return "TP-Link Systems Inc";
    
    // DNA / Sagemcom Broadband (router/modems)
    if (oui.startsWith("38:E1:F4")) return "DNA / Sagemcom Broadband";
    
    // ACCU-TIME SYSTEMS
    if (oui.startsWith("00:60:95")) return "ACCU-TIME SYSTEMS";
    
    // ASUSTek COMPUTER INC. (ASUS routers, laptops, etc.)
    if (oui.startsWith("3C:7C:3F")) return "ASUSTek COMPUTER INC.";
    
    // ZTE Corporation (phones, routers, modems)
    if (oui.startsWith("B8:D4:BC")) return "ZTE Corporation";
    
    // Cypress (common WiFi/BLE chips)
    if (oui.startsWith("00:A0:50")) return "Cypress Semiconductor";
    
    // Silicon Laboratories (common WiFi/BLE chips)
    if (oui.startsWith("5C:C7:C1")) return "Silicon Laboratories";
    
    // Smartwatches and rings
    // Oura (ring) - most common OUIs
    if (oui.startsWith("F4:CF:E2") || oui.startsWith("E4:67:1D") || oui.startsWith("F0:3D:29") ||
        oui.startsWith("C8:3C:85") || oui.startsWith("00:25:7E")) return "Oura Health";
    // Polar (smartwatches) - most common OUIs
    if (oui.startsWith("00:1C:2A") || oui.startsWith("00:17:E5") || oui.startsWith("D4:4B:5E") ||
        oui.startsWith("00:22:D7") || oui.startsWith("00:22:D0")) return "Polar";
    // Garmin (smartwatches) - most common OUIs
    if (oui.startsWith("00:0A:3A") || oui.startsWith("04:FE:31") || oui.startsWith("28:FD:80") ||
        oui.startsWith("20:15:06") || oui.startsWith("E0:42:DC") || oui.startsWith("00:1E:31") ||
        oui.startsWith("10:C6:1F") || oui.startsWith("EC:FE:7E")) return "Garmin";
    // Fitbit (smartwatches) - most common OUIs
    if (oui.startsWith("D0:26:AB") || oui.startsWith("D8:31:34") || oui.startsWith("DC:97:91") ||
        oui.startsWith("F4:F5:DB") || oui.startsWith("DC:3A:5E") || oui.startsWith("18:B4:30") ||
        oui.startsWith("20:F0:76") || oui.startsWith("8C:58:77")) return "Fitbit";
    // Amazfit (smartwatches) - most common OUIs
    if (oui.startsWith("90:03:B7") || oui.startsWith("88:DC:96") || oui.startsWith("0C:8B:FD")) return "Amazfit";
    // Suunto (smartwatches) - most common OUIs
    if (oui.startsWith("E0:68:6D") || oui.startsWith("E0:7F:88") || oui.startsWith("F0:43:47") ||
        oui.startsWith("00:0A:31")) return "Suunto";
    // Fossil (smartwatches) - most common OUIs
    if (oui.startsWith("78:28:CA") || oui.startsWith("B0:35:9F") || oui.startsWith("4C:CC:6A")) return "Fossil";
    
    // Withings (smartwatches/health devices)
    if (oui.startsWith("00:24:E4")) return "Withings";
    
    // Casio (smartwatches)
    if (oui.startsWith("00:0B:07") || oui.startsWith("44:D8:32")) return "Casio";
    
    // Ultrahuman (smart ring)
    if (oui.startsWith("E4:E1:12")) return "Ultrahuman";
    
    // Whoop (fitness tracker)
    if (oui.startsWith("D0:CF:5E")) return "Whoop";

    // PROGMEM OuiTable (binary search) — SoftAP-safe flash subset of Wireshark manuf.
    {
        uint32_t oui24 = 0;
        if (ouiParseMac24(mac, oui24)) {
            const char* n = ouiLookup24(oui24);
            if (n && n[0]) return String(n);
        }
    }

#if ENABLE_MACVENDORS_API
    if (WiFi.status() == WL_CONNECTED && macVendorsApiQueue.size() < MAX_API_QUEUE) {
        bool alreadyQueued = false;
        for (const auto& queuedOui : macVendorsApiQueue) {
            if (queuedOui == oui) {
                alreadyQueued = true;
                break;
            }
        }
        if (!alreadyQueued && ouiCache.count(oui) == 0) {
            macVendorsApiQueue.push_back(oui);
        }
    }
#endif
    return "";
}

// Bluetooth SIG Company ID → short label (ADV manufacturer data, not OUI).
static const char* getBleMfgCompany(uint16_t mfgId) {
    switch (mfgId) {
        case 0x004C: return "Apple";
        case 0x0006: return "Microsoft";
        case 0x004E: return "Avago";
        case 0x0059: return "Nordic";
        case 0x006B: return "Polar";
        case 0x0075: return "Samsung";
        case 0x0087: return "Garmin";
        case 0x009E: return "Bose";
        case 0x009F: return "Suunto";
        case 0x00C3: return "Adidas";
        case 0x00D0: return "Dexcom";
        case 0x00D1: return "Polar EU";
        case 0x00E0: return "Google";
        case 0x0157: return "Xiaomi";
        case 0x0310: return "Fitbit";
        case 0x038F: return "Oura";
        case 0x0499: return "Ruuvi";
        default: return nullptr;
    }
}

// Smart glasses and camera wearables: advertised name or an IEEE-registered OUI.
// A glasses BLE address is usually randomized, so in practice the OUI matches only
// on the WiFi side and with a public BLE address - hence the name markers as well.
// The mark does NOT alarm by itself: it only lifts the device through the FILTER,
// and the normal along-logic decides the alarm just like for any other device.
// No commas in names (the SD log is CSV).
static const char* smartGlassesLabel(const String& id, const String& name) {
    if (name.length() > 0) {
        String n = name;
        n.toUpperCase();
        if (n.indexOf("RAY-BAN") >= 0 || n.indexOf("RAYBAN") >= 0 ||
            n.indexOf("META VIEW") >= 0 || n.indexOf("META QUEST") >= 0 ||
            n.indexOf("OCULUS") >= 0) return "Meta glasses";
        if (n.indexOf("SPECTACLES") >= 0) return "Snap Spectacles";
        if (n.indexOf("ECHO FRAMES") >= 0) return "Amazon Echo Frames";
        if (n.indexOf("EVEN G1") >= 0 || n.indexOf("EVEN REALITIES") >= 0) return "Even Realities";
        if (n.indexOf("XREAL") >= 0 || n.indexOf("NREAL") >= 0) return "Xreal glasses";
        if (n.indexOf("VUZIX") >= 0) return "Vuzix";
        if (n.indexOf("ROKID") >= 0) return "Rokid";
        if (n.indexOf("VITURE") >= 0) return "VITURE";
        if (n.indexOf("HALLIDAY") >= 0) return "Halliday";
        if (n.indexOf("MOVERIO") >= 0) return "Epson Moverio";
        if (n.indexOf("REALWEAR") >= 0) return "RealWear";
        if (n.indexOf("MAGIC LEAP") >= 0) return "Magic Leap";
        if (n.indexOf("VISION PRO") >= 0) return "Apple Vision Pro";
    }
    if (id.length() < 11 || isRandomized(id)) return nullptr;
    String oui = id.substring(0, 8);
    oui.toUpperCase();
    // Meta Platforms Inc - Ray-Ban Meta glasses and Quest headsets share the same OUIs
    if (oui == "48:05:60" || oui == "50:99:03" || oui == "78:C4:FA" || oui == "80:F3:EF" ||
        oui == "84:57:F7" || oui == "88:25:08" || oui == "94:F9:29" || oui == "B4:17:A8" ||
        oui == "C0:DD:8A" || oui == "CC:A1:74" || oui == "D0:B3:C2" || oui == "D4:D6:59" ||
           oui == "F4:4E:35") return "Meta device (glasses or headset)";
    if (oui == "2C:26:17") return "Oculus/Meta headset";
    if (oui == "98:A4:0E") return "Snap Spectacles";
    if (oui == "38:23:DA") return "Even Realities";
    if (oui == "98:DA:92") return "Vuzix";
    if (oui == "60:99:D1") return "Vuzix/Lenovo";
    if (oui == "60:4B:AA") return "Magic Leap";
    if (oui == "B8:25:9A") return "Thalmic/North";
    // Smaller MA-S blocks: only the /28 range belongs to the vendor
    String blk = id.substring(0, 10);
    blk.toUpperCase();
    if (blk == "FC:D2:B6:A") return "Xreal/Nreal";
    if (blk == "04:EE:E8:5" || blk == "50:A0:30:3") return "RealWear";
    return nullptr;
}

// BLE card/report label: LocalName (scan response) → OUI → UUID hint → mfg company/hex → BLE + MAC tail.
String resolveBleDisplayName(const TrackingInfo& info, const String& id) {
    if (info.name.length() > 0) return info.name;

    String dn = getManufacturerInternal(id);
    if (dn.length() > 0) return dn;

    if (info.serviceUUIDs.length() > 0) {
        String uuidUpper = info.serviceUUIDs;
        uuidUpper.toUpperCase();
        if (uuidUpper.indexOf("FE95") >= 0) return "Xiaomi Device";
        if (uuidUpper.indexOf("FE9A") >= 0) return "Tile Tracker";
        if (uuidUpper.indexOf("FE2C") >= 0) return "Fast Pair Device";
        if (uuidUpper.indexOf("FE9F") >= 0) return "Samsung Device";
        if (uuidUpper.indexOf("FE6C") >= 0) return "Apple Device";
        if (uuidUpper.indexOf("FEAA") >= 0) return "Eddystone Beacon";
        if (uuidUpper.indexOf("180F") >= 0 || uuidUpper.indexOf("0000180F") >= 0) return "Battery Service";
        if (uuidUpper.indexOf("180A") >= 0 || uuidUpper.indexOf("0000180A") >= 0) return "Device Info";
        if (uuidUpper.indexOf("1812") >= 0 || uuidUpper.indexOf("00001812") >= 0) return "Human Interface";
        if (uuidUpper.indexOf("1811") >= 0 || uuidUpper.indexOf("00001811") >= 0) return "Alert Notification";
        if (uuidUpper.indexOf("1800") >= 0 || uuidUpper.indexOf("00001800") >= 0) return "Generic Access";
    }

    if (info.manufacturerId > 0) {
        const char* co = getBleMfgCompany(info.manufacturerId);
        if (co) return String(co);
        char hexId[14];
        snprintf(hexId, sizeof(hexId), "MFG 0x%04X", info.manufacturerId);
        return String(hexId);
    }

    // Last resort: still identifiable — not bare "Unnamed"
    String mac = id;
    mac.replace(":", "");
    mac.toUpperCase();
    if (mac.length() >= 4) {
        return String("BLE ") + mac.substring(mac.length() - 4);
    }
    return "BLE";
}

// SD card OUI lookup removed - using only internal list + maclookup.app API
// This simplifies code and improves performance (no SD card reads needed)

// OPTIONAL: Maclookup.app API lookup (can be disabled by setting ENABLE_MACVENDORS_API to false)
#if ENABLE_MACVENDORS_API
#include <WiFiClientSecure.h>
void processMacVendorsApiQueue() {
    if (macVendorsApiQueue.empty()) return;
    if (WiFi.status() != WL_CONNECTED) return;  // Need internet connection
    
    // Rate limiting: minimum 2 seconds between API calls (maclookup.app: 2 req/sec without API key)
    unsigned long now = millis();
    if (now - lastApiCall < API_CALL_INTERVAL) return;
    
    // Process ONE OUI per cycle
    String oui = macVendorsApiQueue.front();
    macVendorsApiQueue.erase(macVendorsApiQueue.begin());
    
    // Skip if already in cache (might have been found from SD card)
    if (ouiCache.count(oui) > 0 && ouiCache[oui].length() > 0) return;
    
    // Build MAC address from OUI (add dummy suffix: 00:00:00)
    String mac = oui + ":00:00:00";
    
    lastApiCall = now;
    
    // Make HTTPS request to maclookup.app API
    WiFiClientSecure client;
    client.setInsecure();  // Skip certificate validation (faster, less secure but OK for public API)
    
    const int httpsPort = 443;
    const char* host = "api.maclookup.app";
    
    if (!client.connect(host, httpsPort)) {
        Serial.print("[API] Failed to connect to ");
        Serial.println(host);
        // Don't cache failure - allow retry later
        return;
    }
    
    // Send HTTP GET request to API V2 endpoint
    client.print("GET /v2/macs/");
    client.print(mac);
    client.println(" HTTP/1.1");
    client.print("Host: ");
    client.println(host);
    client.println("Connection: close");
    client.println();
    
    // Wait for response (with timeout)
    unsigned long timeout = millis() + 5000;  // 5 second timeout
    while (client.available() == 0 && millis() < timeout) {
        delay(10);
    }
    
    if (millis() >= timeout) {
        Serial.println("[API] Request timeout");
        client.stop();
        return;
    }
    
    // Read response (skip HTTP headers, get JSON body)
    String response = "";
    bool headersDone = false;
    while (client.available()) {
        String line = client.readStringUntil('\n');
        line.trim();
        if (line.length() == 0) {
            headersDone = true;  // Empty line = end of headers
            continue;
        }
        if (headersDone) {
            // Accumulate JSON response (may be multiple lines)
            if (response.length() > 0) response += "\n";
            response += line;
        }
    }
    client.stop();
    
    // Parse JSON response to extract "company" field
    // Simple JSON parsing: look for "company":"value"
    String manufacturer = "";
    int companyIndex = response.indexOf("\"company\"");
    if (companyIndex >= 0) {
        int colonIndex = response.indexOf(":", companyIndex);
        if (colonIndex >= 0) {
            int quoteStart = response.indexOf("\"", colonIndex);
            if (quoteStart >= 0) {
                int quoteEnd = response.indexOf("\"", quoteStart + 1);
                if (quoteEnd >= 0) {
                    manufacturer = response.substring(quoteStart + 1, quoteEnd);
                }
            }
        }
    }
    
    // Process response from primary API (maclookup.app)
    if (manufacturer.length() > 0 && manufacturer.length() < 100) {  // Valid manufacturer name
        manufacturer.trim();
        ouiCache[oui] = manufacturer;
        Serial.print("[API] Found manufacturer: ");
        Serial.print(oui);
        Serial.print(" = ");
        Serial.println(manufacturer);
        return;  // Success - no need for fallback
    }
    
    // Primary API didn't find result - try fallback API (macaddress.io)
    #if USE_FALLBACK_API
    Serial.print("[API] Primary API no result, trying fallback for ");
    Serial.println(oui);
    
    // Wait a bit before fallback (respect rate limits)
    delay(500);
    
    WiFiClientSecure clientFallback;
    clientFallback.setInsecure();
    const char* hostFallback = "api.macaddress.io";
    
    if (!clientFallback.connect(hostFallback, httpsPort)) {
        Serial.print("[API] Fallback failed to connect to ");
        Serial.println(hostFallback);
        ouiCache[oui] = "";  // Cache empty to avoid retry
        return;
    }
    
    // Build MAC without colons for macaddress.io (format: AABBCCDDEEFF)
    String macNoColons = mac;
    macNoColons.replace(":", "");
    
    // Send HTTP GET request to macaddress.io API
    clientFallback.print("GET /v1?output=json&search=");
    clientFallback.print(macNoColons);
    clientFallback.println(" HTTP/1.1");
    clientFallback.print("Host: ");
    clientFallback.println(hostFallback);
    clientFallback.println("Connection: close");
    clientFallback.println();
    
    // Wait for response (with timeout)
    timeout = millis() + 5000;
    while (clientFallback.available() == 0 && millis() < timeout) {
        delay(10);
    }
    
    if (millis() >= timeout) {
        Serial.println("[API] Fallback request timeout");
        clientFallback.stop();
        ouiCache[oui] = "";
        return;
    }
    
    // Read fallback response
    String responseFallback = "";
    headersDone = false;
    while (clientFallback.available()) {
        String line = clientFallback.readStringUntil('\n');
        line.trim();
        if (line.length() == 0) {
            headersDone = true;
            continue;
        }
        if (headersDone) {
            if (responseFallback.length() > 0) responseFallback += "\n";
            responseFallback += line;
        }
    }
    clientFallback.stop();
    
    // Parse fallback JSON response (macaddress.io format may differ)
    // Try to find vendor/company name in JSON
    String manufacturerFallback = "";
    int vendorIndex = responseFallback.indexOf("\"vendor\"");
    if (vendorIndex < 0) vendorIndex = responseFallback.indexOf("\"company\"");
    if (vendorIndex < 0) vendorIndex = responseFallback.indexOf("\"organization\"");
    
    if (vendorIndex >= 0) {
        int colonIndex = responseFallback.indexOf(":", vendorIndex);
        if (colonIndex >= 0) {
            int quoteStart = responseFallback.indexOf("\"", colonIndex);
            if (quoteStart >= 0) {
                int quoteEnd = responseFallback.indexOf("\"", quoteStart + 1);
                if (quoteEnd >= 0) {
                    manufacturerFallback = responseFallback.substring(quoteStart + 1, quoteEnd);
                }
            }
        }
    }
    
    // Process fallback response
    if (manufacturerFallback.length() > 0 && manufacturerFallback.length() < 100) {
        manufacturerFallback.trim();
        ouiCache[oui] = manufacturerFallback;
        Serial.print("[API] Fallback found manufacturer: ");
        Serial.print(oui);
        Serial.print(" = ");
        Serial.println(manufacturerFallback);
    } else {
        // Both APIs failed - cache empty
        ouiCache[oui] = "";
        Serial.print("[API] No result from primary or fallback for ");
        Serial.println(oui);
    }
    #else
    // Fallback disabled - just cache empty
    ouiCache[oui] = "";
    Serial.print("[API] No result for ");
    Serial.println(oui);
    #endif
}
#else
// API disabled - empty function
void processMacVendorsApiQueue() {
    // API calls disabled - set ENABLE_MACVENDORS_API to true to enable
}
#endif

bool isRandomized(const String& mac) {
    if (mac.length() < 2) return false;
    char secondChar = toupper(mac.charAt(1));
    // If second character is 2, 6, A or E, it's a randomized/private MAC
    return (secondChar == '2' || secondChar == '6' || secondChar == 'A' || secondChar == 'E');
}

// V2.4.5: Load TIME_WINDOW_3_MS from SD card config file
void loadWindow3Config() {
    if (!sdReady) {
        TIME_WINDOW_3_MS = TIME_WINDOW_3_DEFAULT;  // Use default if SD not ready
        return;
    }
    if (sdBusy) return;
    
    if (!SD.exists("/window3_config.txt")) {
        TIME_WINDOW_3_MS = TIME_WINDOW_3_DEFAULT;  // Use default if file doesn't exist
        return;
    }
    
    sdBusy = true;
    sdBusyStartTime = millis();
    File f = SD.open("/window3_config.txt", FILE_READ);
    if (f) {
        String value = f.readStringUntil('\n');
        value.trim();
        unsigned long configValue = value.toInt();
        if (configValue >= TIME_WINDOW_3_DEFAULT && configValue <= TIME_WINDOW_3_24H) {
            TIME_WINDOW_3_MS = configValue;
            Serial.print("[CONFIG] Loaded TIME_WINDOW_3_MS: ");
            Serial.print(TIME_WINDOW_3_MS / 60000);
            Serial.println(" minutes");
        } else {
            TIME_WINDOW_3_MS = TIME_WINDOW_3_DEFAULT;
        }
        f.close();
    } else {
        TIME_WINDOW_3_MS = TIME_WINDOW_3_DEFAULT;
    }
    sdBusy = false;
}

// V2.4.5: Save TIME_WINDOW_3_MS to SD card config file
void saveWindow3Config() {
    if (!sdReady || sdBusy) return;
    
    sdBusy = true;
    sdBusyStartTime = millis();
    if (SD.exists("/window3_config.txt")) {
        SD.remove("/window3_config.txt");
    }
    
    File f = SD.open("/window3_config.txt", FILE_WRITE);
    if (f) {
        f.println(String(TIME_WINDOW_3_MS));
        f.close();
        Serial.print("[CONFIG] Saved TIME_WINDOW_3_MS: ");
        Serial.print(TIME_WINDOW_3_MS / 60000);
        Serial.println(" minutes");
    }
    sdBusy = false;
}

// V2.MAP1: Load GPS source from SD card config file
void loadGpsSourceConfig() {
    if (!sdReady || sdBusy) {
        preferences.begin("afosca", true);
        int saved = preferences.getInt("gps_source", -1);
        preferences.end();
        if (saved >= 0 && saved <= 2) {
            gpsSource = (GpsSource)saved;
            Serial.print("[NVS] Loaded GPS source: ");
            if (gpsSource == GPS_SOURCE_DEVICE) Serial.println("Device GPS");
            else if (gpsSource == GPS_SOURCE_PHONE) Serial.println("Phone GPS");
            else Serial.println("Both");
        } else {
            Serial.println("[NVS] No GPS source saved, using default");
        }
        return;
    }
    
    if (!SD.exists("/gps_source_config.txt")) {
        preferences.begin("afosca", true);
        int saved = preferences.getInt("gps_source", -1);
        preferences.end();
        if (saved >= 0 && saved <= 2) {
            gpsSource = (GpsSource)saved;
            Serial.print("[NVS] Loaded GPS source (no SD file): ");
            if (gpsSource == GPS_SOURCE_DEVICE) Serial.println("0 Device");
            else if (gpsSource == GPS_SOURCE_PHONE) Serial.println("1 Phone");
            else Serial.println("2 Both");
        } else {
            Serial.print("[CONFIG] GPS source config not found, using default: ");
            if (gpsSource == GPS_SOURCE_DEVICE) Serial.println("0 Device");
            else if (gpsSource == GPS_SOURCE_PHONE) Serial.println("1 Phone");
            else Serial.println("2 Both");
        }
        return;
    }
    
    sdBusy = true;
    sdBusyStartTime = millis();
    File f = SD.open("/gps_source_config.txt", FILE_READ);
    if (f) {
        String value = f.readStringUntil('\n');
        value.trim();
        int sourceValue = value.toInt();
        if (sourceValue >= 0 && sourceValue <= 2) {
            gpsSource = (GpsSource)sourceValue;
            Serial.print("[CONFIG] Loaded GPS source: ");
            if (gpsSource == GPS_SOURCE_DEVICE) Serial.println("Device GPS");
            else if (gpsSource == GPS_SOURCE_PHONE) Serial.println("Phone GPS");
            else Serial.println("Both");
        }
        f.close();
    }
    sdBusy = false;
}

// V2.MAP1: Save GPS source to SD card config file
void saveGpsSourceConfig() {
    preferences.begin("afosca", false);
    preferences.putInt("gps_source", (int)gpsSource);
    preferences.end();

    if (!sdReady || sdBusy) return;
    
    sdBusy = true;
    sdBusyStartTime = millis();
    if (SD.exists("/gps_source_config.txt")) {
        SD.remove("/gps_source_config.txt");
    }
    
    File f = SD.open("/gps_source_config.txt", FILE_WRITE);
    if (f) {
        f.println(String((int)gpsSource));
        f.close();
        Serial.print("[CONFIG] Saved GPS source: ");
        Serial.println((int)gpsSource);
    }
    sdBusy = false;
}

// V2.MAP1: Load GPS lock state from SD card or NVS
void loadGpsLockConfig() {
    if (!sdReady || sdBusy) {
        preferences.begin("afosca", true);
        int saved = preferences.getInt("gps_lock", -1);
        preferences.end();
        if (saved >= 0) {
            gpsSourceLocked = (saved == 1);
            Serial.print("[NVS] Loaded GPS lock: ");
            Serial.println(gpsSourceLocked ? "Locked" : "Unlocked");
        }
        return;
    }
    
    if (!SD.exists("/gps_lock_config.txt")) {
        preferences.begin("afosca", true);
        int saved = preferences.getInt("gps_lock", -1);
        preferences.end();
        if (saved >= 0) {
            gpsSourceLocked = (saved == 1);
            Serial.print("[NVS] Loaded GPS lock (no SD file): ");
            Serial.println(gpsSourceLocked ? "Locked" : "Unlocked");
        }
        return;
    }
    
    sdBusy = true;
    sdBusyStartTime = millis();
    File f = SD.open("/gps_lock_config.txt", FILE_READ);
    if (f) {
        String value = f.readStringUntil('\n');
        value.trim();
        gpsSourceLocked = (value.toInt() == 1);
        Serial.print("[CONFIG] Loaded GPS lock: ");
        Serial.println(gpsSourceLocked ? "Locked" : "Unlocked");
        f.close();
    }
    sdBusy = false;
}

// V2.MAP1: Save GPS lock state to SD card config file
void saveGpsLockConfig() {
    preferences.begin("afosca", false);
    preferences.putInt("gps_lock", gpsSourceLocked ? 1 : 0);
    preferences.end();

    if (!sdReady || sdBusy) return;
    
    sdBusy = true;
    sdBusyStartTime = millis();
    if (SD.exists("/gps_lock_config.txt")) {
        SD.remove("/gps_lock_config.txt");
    }
    
    File f = SD.open("/gps_lock_config.txt", FILE_WRITE);
    if (f) {
        f.println(String(gpsSourceLocked ? "1" : "0"));
        f.close();
        Serial.print("[CONFIG] Saved GPS lock: ");
        Serial.println(gpsSourceLocked ? "Locked" : "Unlocked");
    }
    sdBusy = false;
}

// Load filter state from internal NVS memory (fast, no SD card wear)
void loadFilterConfig() {
    preferences.begin("afosca", true);  // Read-only mode, namespace "afosca"
    
    // Get filter state, default to true (enabled) if not found
    filterEnabled = preferences.getBool("filter", true);
    
    preferences.end();
    
    Serial.print("[CONFIG] Loaded filter state from NVS: ");
    Serial.println(filterEnabled ? "Enabled" : "Disabled");
}

// Save filter state to internal NVS memory (fast, no SD card wear)
void saveFilterConfig() {
    preferences.begin("afosca", false);  // Read-write mode
    
    preferences.putBool("filter", filterEnabled);
    
    preferences.end();
    
    Serial.print("[CONFIG] Saved filter state to NVS: ");
    Serial.println(filterEnabled ? "Enabled" : "Disabled");
}

void saveWhitelistToNVS() {
    preferences.begin("afosca", false);
    String packed = "";
    int count = 0;
    for (auto const& id : whitelist) {
        if (packed.length() + id.length() + 1 > 3800) break;
        if (packed.length() > 0) packed += ";";
        packed += id;
        count++;
    }
    preferences.putString("wl_data", packed);
    preferences.putInt("wl_count", count);
    preferences.end();
    Serial.print("[NVS] Saved whitelist backup: ");
    Serial.print(count);
    Serial.println(" items");
}

void loadWhitelistFromNVS() {
    preferences.begin("afosca", true);
    int count = preferences.getInt("wl_count", 0);
    if (count == 0) {
        preferences.end();
        Serial.println("[NVS] No whitelist backup found");
        return;
    }
    String packed = preferences.getString("wl_data", "");
    preferences.end();
    if (packed.length() == 0) {
        Serial.println("[NVS] WARNING: wl_count>0 but wl_data empty - NVS may be corrupt");
        return;
    }
    
    whitelist.clear();
    int loaded = 0;
    int start = 0;
    for (int i = 0; i <= (int)packed.length(); i++) {
        if (i == (int)packed.length() || packed.charAt(i) == ';') {
            if (i > start) {
                String mac = packed.substring(start, i);
                mac.trim();
                if (mac.length() >= 17) {
                    whitelist.insert(mac);
                    loaded++;
                }
            }
            start = i + 1;
        }
    }
    Serial.print("[NVS] Loaded whitelist backup: ");
    Serial.print(loaded);
    Serial.print(" items (stored count: ");
    Serial.print(count);
    Serial.println(")");
}

// Load hotspot SSID and password from SD card
void loadHotspotConfig() {
    if (!sdReady) {
        Serial.println("[HOTSPOT] SD card not ready, cannot load hotspot config!");
        return;
    }
    if (sdBusy) {
        Serial.println("[HOTSPOT] SD busy, skipping hotspot config load");
        return;
    }
    
    if (!SD.exists("/hotspot_config.txt")) {
        Serial.println("[HOTSPOT] File /hotspot_config.txt does not exist!");
        Serial.println("[HOTSPOT] Create file with format:");
        Serial.println("[HOTSPOT] SSID=YourHotspotName");
        Serial.println("[HOTSPOT] PASSWORD=YourPassword");
        Serial.println("[HOTSPOT] STATIC_IP=192.168.43.100  (optional, default IP)");
        Serial.println("[HOTSPOT] GATEWAY=192.168.43.1      (optional, default gateway)");
        Serial.println("[HOTSPOT] USE_STATIC_IP=1           (optional, 1=yes, 0=no, default=1)");
        return;
    }
    
    sdBusy = true;
    sdBusyStartTime = millis();
    File f = SD.open("/hotspot_config.txt", FILE_READ);
    if (f) {
        Serial.println("[HOTSPOT] Reading hotspot config from SD card...");
        while (f.available()) {
            String line = f.readStringUntil('\n');
            line.trim();
            
            if (line.length() == 0) continue;
            
            // Parse SSID=value or PASSWORD=value format
            int eqPos = line.indexOf('=');
            if (eqPos > 0) {
                String key = line.substring(0, eqPos);
                key.trim();
                key.toUpperCase();
                String value = line.substring(eqPos + 1);
                value.trim();
                
                if (key == "SSID") {
                    hotspot_ssid = value;
                    Serial.print("[HOTSPOT] Loaded SSID: ");
                    Serial.println(hotspot_ssid);
                } else if (key == "PASSWORD") {
                    hotspot_password = value;
                    Serial.print("[HOTSPOT] Loaded PASSWORD: ");
                    Serial.println(hotspot_password.length() > 0 ? "***" : "(empty)");
                } else if (key == "STATIC_IP") {
                    // Parse IP address (format: 192.168.43.100)
                    int dots = 0;
                    int lastDot = -1;
                    int octets[4] = {0};
                    bool valid = true;
                    for (int i = 0; i < value.length() && dots < 4; i++) {
                        if (value[i] == '.') {
                            if (dots < 3) {
                                String octet = value.substring(lastDot + 1, i);
                                octets[dots] = octet.toInt();
                                if (octets[dots] < 0 || octets[dots] > 255) valid = false;
                                dots++;
                                lastDot = i;
                            }
                        }
                    }
                    if (dots == 3 && valid) {
                        String octet = value.substring(lastDot + 1);
                        octets[3] = octet.toInt();
                        if (octets[3] >= 0 && octets[3] <= 255) {
                            static_ip = IPAddress(octets[0], octets[1], octets[2], octets[3]);
                            use_static_ip = true;
                            Serial.print("[HOTSPOT] Loaded STATIC_IP: ");
                            Serial.println(static_ip);
                        }
                    }
                } else if (key == "GATEWAY") {
                    // Parse gateway IP (format: 192.168.43.1)
                    int dots = 0;
                    int lastDot = -1;
                    int octets[4] = {0};
                    bool valid = true;
                    for (int i = 0; i < value.length() && dots < 4; i++) {
                        if (value[i] == '.') {
                            if (dots < 3) {
                                String octet = value.substring(lastDot + 1, i);
                                octets[dots] = octet.toInt();
                                if (octets[dots] < 0 || octets[dots] > 255) valid = false;
                                dots++;
                                lastDot = i;
                            }
                        }
                    }
                    if (dots == 3 && valid) {
                        String octet = value.substring(lastDot + 1);
                        octets[3] = octet.toInt();
                        if (octets[3] >= 0 && octets[3] <= 255) {
                            gateway = IPAddress(octets[0], octets[1], octets[2], octets[3]);
                            dns = gateway;  // DNS usually same as gateway
                            Serial.print("[HOTSPOT] Loaded GATEWAY: ");
                            Serial.println(gateway);
                        }
                    }
                } else if (key == "USE_STATIC_IP") {
                    String valueUpper = value;
                    valueUpper.toUpperCase();
                    use_static_ip = (value == "1" || valueUpper == "TRUE");
                    Serial.print("[HOTSPOT] USE_STATIC_IP: ");
                    Serial.println(use_static_ip ? "YES" : "NO");
                }
            }
        }
        f.close();
        
        if (hotspot_ssid.length() == 0) {
            Serial.println("[HOTSPOT] ERROR: SSID not found in config file!");
        }
        if (hotspot_password.length() == 0) {
            Serial.println("[HOTSPOT] WARNING: PASSWORD is empty!");
        }
    } else {
        Serial.println("[HOTSPOT] ERROR: Failed to open /hotspot_config.txt");
    }
    sdBusy = false;
}

bool isRouterByName(const String& name) {
    if (name.length() == 0) return false;
    
    String nameLower = name;
    nameLower.toLowerCase();
    
    for (int i = 0; i < routerKeywordCount; i++) {
        if (nameLower.indexOf(routerKeywords[i]) != -1) {
            return true;
        }
    }
    return false;
}

static time_t gpsUtcFromTm(const struct tm& t) {
    int y = t.tm_year + 1900;
    int m = t.tm_mon + 1;
    y -= (m <= 2);
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + t.tm_mday - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    const int days = era * 146097 + (int)doe - 719468;
    return (time_t)days * 86400L + t.tm_hour * 3600L + t.tm_min * 60L + t.tm_sec;
}

void applyGpsClock() {
    if (!gps.date.isValid() || !gps.time.isValid()) return;
    if (gps.date.year() < 2024) return;
    if (gps.time.age() > 3000) return;

    struct tm t;
    memset(&t, 0, sizeof(t));
    t.tm_year = gps.date.year() - 1900;
    t.tm_mon = gps.date.month() - 1;
    t.tm_mday = gps.date.day();
    t.tm_hour = gps.time.hour();
    t.tm_min = gps.time.minute();
    t.tm_sec = gps.time.second();
    time_t utc = gpsUtcFromTm(t);
    if (utc < AFOSCA_MIN_VALID_EPOCH) return;

    time_t now = time(nullptr);
    if (now >= AFOSCA_MIN_VALID_EPOCH && llabs((long long)now - (long long)utc) < 3) return;

    struct timeval tv;
    tv.tv_sec = utc;
    tv.tv_usec = 0;
    if (settimeofday(&tv, nullptr) != 0) return;

    // SoftAP client: clock only — walking the map during page load stalls TCP.
    if (WiFi.softAPgetStationNum() > 0) {
        static bool loggedClient = false;
        if (!loggedClient) {
            loggedClient = true;
            Serial.println("[GPS] Clock set (stamp skipped — SoftAP client)");
        }
    } else {
        // millis() has run since boot. Findings seen before this lock have epoch 0.
        unsigned long msNow = millis();
        int stamped = 0;
        for (auto& pair : potentialFollowers) {
            TrackingInfo& info = pair.second;
            if (info.lastSeenEpoch == 0 && info.lastSeen != 0 && msNow >= info.lastSeen) {
                time_t age = (time_t)((msNow - info.lastSeen) / 1000UL);
                if (utc > age) {
                    info.lastSeenEpoch = utc - age;
                    stamped++;
                }
            }
            if (info.firstSeenEpoch == 0 && info.firstSeen != 0 && msNow >= info.firstSeen) {
                time_t age = (time_t)((msNow - info.firstSeen) / 1000UL);
                if (utc > age) info.firstSeenEpoch = utc - age;
            }
        }
        // Do NOT set needsSaveFindings — Serial: stamp→SD thrash→minFree≈1kB→SoftAP death.
        if (stamped > 0) {
            Serial.printf("[GPS] Boot counter stamped %d findings (SD deferred)\n", stamped);
        }
    }

    static bool logged = false;
    if (!logged) {
        logged = true;
        struct tm local;
        localtime_r(&utc, &local);
        Serial.printf("[GPS] Clock from satellites %04d-%02d-%02d %02d:%02d:%02d local\n",
            local.tm_year + 1900, local.tm_mon + 1, local.tm_mday,
            local.tm_hour, local.tm_min, local.tm_sec);
    }
}

// Reject SoftAP phone-geo / glitch NMEA teleports (10–100+ km).
static bool gpsHaveAcceptedFix = false;
static unsigned long gpsAcceptedAtMs = 0;

static bool gpsCoordsInRange(double lat, double lon) {
    return lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0 &&
           !(lat == 0.0 && lon == 0.0);
}

static bool gpsJumpOk(double lat, double lon) {
    if (!gpsHaveAcceptedFix) return true;
    double d = TinyGPSPlus::distanceBetween(currentLat, currentLon, lat, lon);
    unsigned long dt = millis() - gpsAcceptedAtMs;
    if (dt < 500UL) dt = 500UL;
    if (d > 50000.0 && dt < 120000UL) return false;
    if (d > 5000.0 && dt < 15000UL) return false;
    double kmh = (d / 1000.0) / (dt / 3600000.0);
    if (d > 500.0 && kmh > 400.0) return false;
    return true;
}

static void gpsCommitFix(double lat, double lon) {
    currentLat = lat;
    currentLon = lon;
    lastGoodLat = lat;
    lastGoodLon = lon;
    haveLastGoodFix = true;
    gpsValid = true;
    gpsHaveAcceptedFix = true;
    gpsAcceptedAtMs = millis();
}

void updateGpsCoordinates() {
    unsigned long now = millis();
    bool needsFullUpdate = (now - lastGpsUpdate >= GPS_UPDATE_INTERVAL);

    if (gpsSource == GPS_SOURCE_PHONE) {
        if (lastPhoneLocationUpdate > 0 &&
            (now - lastPhoneLocationUpdate) < 300000UL &&
            gpsCoordsInRange(currentLat, currentLon)) {
            gpsValid = true;
        } else if (gpsModuleDetected && gps.location.isValid() &&
                   gps.location.age() < 10000UL) {
            double lat = gps.location.lat();
            double lon = gps.location.lng();
            if (gpsCoordsInRange(lat, lon) && gpsJumpOk(lat, lon)) gpsCommitFix(lat, lon);
            else gpsValid = false;
        } else {
            static unsigned long startupTime = 0;
            if (startupTime == 0) startupTime = now;
            if (!(lastPhoneLocationUpdate == 0 && (now - startupTime) < 15000UL)) {
                gpsValid = false;
            }
        }
        if (!needsFullUpdate) return;
        lastGpsUpdate = now;
    } else if (gpsSource == GPS_SOURCE_DEVICE) {
        lastGpsUpdate = now;
        if (!gpsModuleDetected) {
            gpsValid = false;
        } else if (gps.location.isValid() && gps.location.age() < 10000UL) {
            double lat = gps.location.lat();
            double lon = gps.location.lng();
            if (gpsCoordsInRange(lat, lon) && gpsJumpOk(lat, lon)) gpsCommitFix(lat, lon);
            else gpsValid = false;
        } else {
            gpsValid = false;
        }
    } else if (gpsSource == GPS_SOURCE_BOTH) {
        lastGpsUpdate = now;
        bool phoneValid = (lastPhoneLocationUpdate > 0 &&
                          (now - lastPhoneLocationUpdate) < 300000UL &&
                          gpsCoordsInRange(currentLat, currentLon));
        if (phoneValid) {
            gpsValid = true;
        } else if (gps.location.isValid() && gps.location.age() < 10000UL) {
            double lat = gps.location.lat();
            double lon = gps.location.lng();
            if (gpsCoordsInRange(lat, lon) && gpsJumpOk(lat, lon)) gpsCommitFix(lat, lon);
            else gpsValid = false;
        } else {
            gpsValid = false;
        }
    }
}

void gpsMarkBaudWindowStart() {
    gpsPassAtBaudStart = gps.passedChecksum();
    gpsFailAtBaudStart = gps.failedChecksum();
    gpsCharsAtBaudStart = gps.charsProcessed();
}

static uint32_t gpsWinPass() {
    uint32_t p = gps.passedChecksum();
    return (p >= gpsPassAtBaudStart) ? (p - gpsPassAtBaudStart) : p;
}
static uint32_t gpsWinFail() {
    uint32_t f = gps.failedChecksum();
    return (f >= gpsFailAtBaudStart) ? (f - gpsFailAtBaudStart) : f;
}
static uint32_t gpsWinChars() {
    uint32_t c = gps.charsProcessed();
    return (c >= gpsCharsAtBaudStart) ? (c - gpsCharsAtBaudStart) : c;
}

// Solid baud: rising passes + low fail ratio, or real GGA/RMC content.
bool gpsBaudWindowSolid() {
    uint32_t p = gpsWinPass();
    uint32_t f = gpsWinFail();
    uint32_t total = p + f;
    bool hasLoc = gps.location.isValid() && gps.location.age() < 10000UL;
    bool hasSats = gps.satellites.isValid();  // value may be 0 briefly; validity matters
    if (hasLoc || hasSats) {
        return p >= 2;  // don't trust a single lucky checksum
    }
    if (p >= 5 && f <= p) return true;
    if (p >= 8 && total > 0 && (p * 100UL) / total >= 60UL) return true;
    return false;
}

// Bad baud: enough samples and fails dominate (or rare lucky pass amid garbage).
bool gpsBaudWindowBad() {
    uint32_t p = gpsWinPass();
    uint32_t f = gpsWinFail();
    uint32_t total = p + f;
    if (gpsWinChars() < 200 && total < 3) return false;  // still warming up
    if (p == 0 && f >= 3) return true;
    if (total >= 5 && p > 0 && f > (p * 5UL)) return true;  // fail >> pass
    if (total >= 10 && (p * 100UL) / total < 20UL) return true;
    return false;
}

void gpsApplyBaud(long baud, int indexHint) {
    gpsCurrentBaud = baud;
    if (indexHint >= 0 && indexHint < gpsBaudRateCount) {
        gpsBaudIndex = indexHint;
    } else {
        gpsBaudIndex = 0;
        for (int i = 0; i < gpsBaudRateCount; i++) {
            if (gpsBaudRates[i] == baud) {
                gpsBaudIndex = i;
                break;
            }
        }
    }
    Serial1.end();
    Serial1.setRxBufferSize(1024);
    Serial1.begin(gpsCurrentBaud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    gpsMarkBaudWindowStart();
    gpsSerialStartTime = millis();
    gpsLastDiagCheck = millis();
    gpsNoDataWarningShown = false;
    gpsModuleDetected = false;
    gpsBaudConfirmed = false;
    gpsRxTxSwapped = false;
    gpsBaudChangePending = false;
}

bool gpsTryNextBaud(bool allowBaudSwitch) {
    if (!allowBaudSwitch) {
        gpsBaudChangePending = true;
        Serial.println("[GPS] AUTO-BAUD: queued (SoftAP busy)");
        return false;
    }
    // Saved baud was wrong — restart full hunt from 9600 instead of skipping earlier rates.
    if (gpsBaudLoadedFromNvs) {
        gpsBaudLoadedFromNvs = false;
        preferences.begin("afosca", false);
        preferences.putInt("gps_baud", 0);
        preferences.end();
        gpsBaudIndex = -1;
        gpsBaudHuntRound = 0;
        Serial.println("[GPS] AUTO-BAUD: cleared bad saved baud — full hunt");
    }
    gpsBaudIndex++;
    if (gpsBaudIndex >= gpsBaudRateCount) {
        // M100-5883 factory is often 9600 — do not abandon after one noisy SoftAP pass.
        if (gpsBaudHuntRound < 1) {
            gpsBaudHuntRound = 1;
            gpsBaudIndex = 0;
            gpsApplyBaud(9600, 0);
            Serial.println("[GPS] AUTO-BAUD: M100-5883 retry factory 9600 (listen-only, longer window)");
            return true;
        }
        // Stay on factory 9600 listen-only — AT5883 cold fix can still arrive later.
        const bool sawUart = (gps.charsProcessed() > 0);
        gpsBaudChangePending = false;
        gpsApplyBaud(9600, 0);
        gpsAutoBaudDone = true;
        gpsSwapWarningShown = true;
        // RX/TX! only if we never saw UART bytes; otherwise wait for solid NMEA outdoors.
        gpsRxTxSwapped = !sawUart;
        Serial.println("[GPS] AUTO-BAUD: All rates + 9600 retry — none solid yet");
        Serial.println("[GPS] Staying on 9600 listen-only (M100-5883). Open sky OK for minutes.");
        if (!sawUart) {
            Serial.println("[GPS] No UART bytes seen — check GPS TX → GPIO4 (or swap 4/5)");
        }
        return false;
    }
    gpsApplyBaud(gpsBaudRates[gpsBaudIndex], gpsBaudIndex);
    Serial.print("[GPS] AUTO-BAUD: Trying ");
    Serial.print(gpsCurrentBaud);
    Serial.println(" baud...");
    return true;
}

void loadGpsBaudConfig() {
    preferences.begin("afosca", true);
    int saved = preferences.getInt("gps_baud", 0);
    preferences.end();
    gpsBaudLoadedFromNvs = false;
    if (saved <= 0) return;
    for (int i = 0; i < gpsBaudRateCount; i++) {
        if (gpsBaudRates[i] == saved) {
            gpsCurrentBaud = saved;
            gpsBaudIndex = i;
            gpsBaudLoadedFromNvs = true;
            Serial.print("[NVS] Loaded GPS baud: ");
            Serial.println(saved);
            return;
        }
    }
    Serial.print("[NVS] Ignoring unknown GPS baud: ");
    Serial.println(saved);
}

void saveGpsBaudConfig() {
    // Never NVS/SD from GPS confirm path — flag only (SoftAP death after "[NVS] Saved GPS baud").
    needsSaveGpsBaud = true;
}

static void flushGpsBaudConfigIfDue() {
    if (!needsSaveGpsBaud) return;
    if (!softApHeavyIoOk()) return;
#if !AFOSCA_GPS_AUTO_BAUD
    // Fixed 115200: skip rewrite if already stored (confirm every boot used to flash+SD).
    if (gpsCurrentBaud == GPS_BAUD) {
        needsSaveGpsBaud = false;
        Serial.println("[NVS] GPS baud unchanged (fixed) — skip flash/SD");
        return;
    }
#endif
    needsSaveGpsBaud = false;
    preferences.begin("afosca", false);
    preferences.putInt("gps_baud", (int)gpsCurrentBaud);
    preferences.end();
    Serial.print("[NVS] Saved GPS baud: ");
    Serial.println(gpsCurrentBaud);
#if AFOSCA_GPS_AUTO_BAUD
    if (!sdReady || sdBusy) return;
    sdBusy = true;
    sdBusyStartTime = millis();
    if (SD.exists("/gps_baud_config.txt")) SD.remove("/gps_baud_config.txt");
    File f = SD.open("/gps_baud_config.txt", FILE_WRITE);
    if (f) {
        f.println(String((int)gpsCurrentBaud));
        f.close();
    }
    sdBusy = false;
#endif
}

// SoftAP-safe GPS UART: encode NMEA on every path (incl. phone on AP).
// Do NOT lock baud on a single lucky checksum — require solid window quality.
void serviceGpsUart(int maxBytes, bool allowBaudSwitch) {
    const bool softApClient = (WiFi.softAPgetStationNum() > 0);
    // Never Serial1.end / NVS / SD / baud hunt while phone on SoftAP.
    if (softApClient) allowBaudSwitch = false;

    // UART overflow dump only when idle — dumping hundreds of bytes stalls SoftAP TCP.
    if (!softApClient) {
        int avail = Serial1.available();
        if (avail > 700) {
            int dump = avail - 200;
            while (dump-- > 0 && Serial1.available() > 0) (void)Serial1.read();
        }
    }

    int gpsBytes = 0;
    while (Serial1.available() > 0 && gpsBytes < maxBytes) {
        gps.encode((char)Serial1.read());
        gpsBytes++;
    }
    if (gpsBytes > 0) applyGpsClock();
    updateGpsCoordinates();

    // Phone on AP: encode + coords only — Serial/NVS/SD/baud freeze SoftAP.
    if (softApClient) return;

    // Confirm solid baud (never on pass==1 amid fail>>pass).
    if (!gpsBaudConfirmed && gpsBaudWindowSolid()) {
        gpsBaudConfirmed = true;
        gpsModuleDetected = true;
        gpsAutoBaudDone = true;
        gpsRxTxSwapped = false;
        gpsBaudChangePending = false;
        Serial.println("[GPS] External GPS module detected - solid NMEA");
        Serial.print("[GPS] Window pass=");
        Serial.print(gpsWinPass());
        Serial.print(" fail=");
        Serial.print(gpsWinFail());
        Serial.print(" baud=");
        Serial.println(gpsCurrentBaud);
        Serial.print("[GPS] Satellites valid=");
        Serial.print(gps.satellites.isValid() ? 1 : 0);
        Serial.print(" value=");
        Serial.print(gps.satellites.isValid() ? gps.satellites.value() : 0);
        Serial.print(" loc=");
        Serial.println(gps.location.isValid() ? "yes" : "no");
        saveGpsBaudConfig();  // deferred flag only
    }

    // Throttled diag — never with SoftAP client (already returned); 30s idle.
    static unsigned long lastGpsStatusLog = 0;
    if (safeTimeDiff(millis(), lastGpsStatusLog) > 30000UL) {
        lastGpsStatusLog = millis();
        Serial.printf("[GPS] diag baud=%ld chars=%u pass=%u fail=%u sats=%u loc=%d conf=%d\n",
                      (long)gpsCurrentBaud,
                      (unsigned)gps.charsProcessed(),
                      (unsigned)gps.passedChecksum(),
                      (unsigned)gps.failedChecksum(),
                      (unsigned)(gps.satellites.isValid() ? gps.satellites.value() : 0),
                      gps.location.isValid() ? 1 : 0,
                      gpsBaudConfirmed ? 1 : 0);
    }

#if AFOSCA_GPS_AUTO_BAUD
    // Flush deferred baud change as soon as allowed.
    if (gpsBaudChangePending && allowBaudSwitch && !gpsBaudConfirmed && !gpsAutoBaudDone) {
        gpsTryNextBaud(true);
    }

    if (!gpsBaudConfirmed) {
        unsigned long elapsed = safeTimeDiff(millis(), gpsSerialStartTime);
        unsigned long diagInterval = gpsAutoBaudDone ? 60000UL : 8000UL;
        if (!gpsAutoBaudDone && gpsCurrentBaud == 9600) {
            diagInterval = (gpsBaudHuntRound > 0) ? 15000UL : 12000UL;
        }
        if (elapsed > diagInterval && safeTimeDiff(millis(), gpsLastDiagCheck) > diagInterval) {
            gpsLastDiagCheck = millis();
            uint32_t wChars = gpsWinChars();
            uint32_t wPass = gpsWinPass();
            uint32_t wFail = gpsWinFail();

            if (wChars == 0 && gps.charsProcessed() == gpsCharsAtBaudStart) {
                if (!gpsNoDataWarningShown) {
                    gpsNoDataWarningShown = true;
                    Serial.println("[GPS] WARNING: No UART bytes from GPS after wait");
                    Serial.println("[GPS] Check: GPS TX → ESP32 GPIO4, power (5V), GND");
                }
                if (elapsed > 40000UL && !gpsAutoBaudDone) {
                    gpsAutoBaudDone = true;
                    Serial.println("[GPS] No UART data after 40s — module not heard on GPIO4");
                }
            } else if (!gpsAutoBaudDone && gpsBaudWindowBad()) {
                Serial.print("[GPS] AUTO-BAUD: weak/wrong baud — next");
                gpsModuleDetected = false;
                gpsTryNextBaud(allowBaudSwitch);
            } else if (!gpsAutoBaudDone && wChars > 0 && wPass == 0 && wFail == 0) {
                Serial.print("[GPS] Waiting for full NMEA sentences (wchars=");
                Serial.print(wChars);
                Serial.println(")");
            } else if (!gpsAutoBaudDone && wPass > 0 && !gpsBaudWindowSolid() && elapsed > 12000UL) {
                gpsModuleDetected = false;
                gpsTryNextBaud(allowBaudSwitch);
            }
        }
    } else {
        static unsigned long lastSolidRecheck = 0;
        if (safeTimeDiff(millis(), lastSolidRecheck) > 30000UL) {
            lastSolidRecheck = millis();
            if (gpsBaudWindowBad() &&
                !(gps.location.isValid() && gps.location.age() < 15000UL) &&
                !gps.satellites.isValid()) {
                Serial.println("[GPS] Confirmed baud went bad — resuming AUTO-BAUD");
                gpsBaudConfirmed = false;
                gpsModuleDetected = false;
                gpsAutoBaudDone = false;
                gpsTryNextBaud(allowBaudSwitch);
            }
        }
    }
#else
    // Fixed 115200: wait for solid NMEA; never Serial1.end / baud hunt.
    if (!gpsBaudConfirmed) {
        unsigned long elapsed = safeTimeDiff(millis(), gpsSerialStartTime);
        if (elapsed > 15000UL && safeTimeDiff(millis(), gpsLastDiagCheck) > 15000UL) {
            gpsLastDiagCheck = millis();
            if (gps.charsProcessed() == 0 && !gpsNoDataWarningShown) {
                gpsNoDataWarningShown = true;
                Serial.println("[GPS] WARNING: No UART bytes at 115200 — check GPS TX→ESP_RXD GPIO17, VCC (VBAT/3V3), GND");
            } else if (gps.charsProcessed() > 0 && gpsWinPass() == 0) {
                Serial.println("[GPS] Bytes at 115200 but no NMEA yet (wait / open sky)");
            }
        }
    }
    (void)allowBaudSwitch;
#endif
}

void processDevice(String type, String id, int rssi, String name, int wifiChannel) {
    id.toUpperCase();
    
    // Filter out randomized MAC addresses from tracking (but still allow them to be shown on randomized page)
    // Note: We don't filter here - we'll filter in display logic instead to allow viewing randomized MACs
    
    // Routers are WiFi APs only. BLE names like "Home", "Nokia", "Huawei", "mobile"
    // must NEVER mark a device as a router (that put phones on the Routers page as [BLE]).
    const bool isWifiHit = (type == "WiFi");
    bool isR = (knownRouters.count(id) > 0);
    if (isWifiHit && !isR && name.length() > 0) {
        isR = isRouterByName(name);
    }

    // Smart glasses are marked in the name so they show on the card, in the log and in the report.
    // The alarm level is not touched - the along-logic decides it as for any other device.
    if (name.indexOf("[GLASSES]") < 0) {
        const char* glasses = smartGlassesLabel(id, name);
        if (glasses) {
            name = (name.length() > 0) ? (String("[GLASSES] ") + name)
                                       : (String("[GLASSES] ") + glasses);
        }
    }

    unsigned long now = millis();

    // Kalman filtering for BLE and WiFi RSSI per MAC address
    if (type == "BLE" || type == "WiFi") {
        float rawRssi = (float)rssi;
        auto itFilter = rssiFilters.find(id);
        if (itFilter == rssiFilters.end()) {
            // First measurement for this device
            rssiFilters.emplace(id, KalmanFilter(0.01f, 2.0f, 1.0f, rawRssi));
            itFilter = rssiFilters.find(id);
        }
        float filtered = itFilter->second.update(rawRssi);
        rssi = (int)roundf(filtered);
    }
    
    if (potentialFollowers.count(id)) {
        auto& it = potentialFollowers[id];
        
        // ===== ENCOUNTER DETECTION =====
        // New encounter if: 5+ min gap OR 500m+ distance from last encounter
        bool newEncounter = false;
        unsigned long timeSinceLastSeen = safeTimeDiff(now, it.lastSeen);
        
        // Time-based encounter detection
        if (timeSinceLastSeen > ENCOUNTER_GAP_MS) {
            newEncounter = true;
        }
        
        // Distance-based encounter detection (if GPS available)
        if (!newEncounter && gpsValid && it.encounterLat != 0.0) {
            double distFromEncounter = TinyGPSPlus::distanceBetween(
                it.encounterLat, it.encounterLon, currentLat, currentLon);
            if (distFromEncounter > ENCOUNTER_DISTANCE_M) {
                newEncounter = true;
            }
        }
        
        if (newEncounter) {
            it.lastEncounterEnd = it.lastSeen;  // Previous encounter ended
            it.lastEncounterStart = now;        // New encounter starts
            it.encounterCount++;
            it.needsSave = true;
            needsSaveFindings = true;  // ensure SD flush
            if (gpsValid) {
                it.encounterLat = currentLat;
                it.encounterLon = currentLon;
            }
            
            // Serial.print("NEW ENCOUNTER #");
            // Serial.print(it.encounterCount);
            // Serial.print(" for ");
            // Serial.println(id);
        }
        
        // Update basic tracking
        touchSeenTimestamps(it, now);
        it.lastRSSI = rssi;
        
        // Track RSSI range
        if (rssi < it.minRSSI) it.minRSSI = rssi;
        if (rssi > it.maxRSSI) it.maxRSSI = rssi;
        
        // V2.4.5: Update RSSI variance and time windows
        updateRssiVariance(it, rssi);
        
        if (name.length() > 0) {
            it.name = name;
        }

        // WiFi AP sighting is authoritative (same MAC is often seen first as BLE setup).
        // BLE must not lock the type forever, and must not keep a false isRouter flag.
        if (isWifiHit) {
            it.type = "WiFi";
            if (isR) it.isRouter = true;
        } else if (it.type == "Unknown" || it.type.length() == 0) {
            it.type = type;
            if (knownRouters.count(id) == 0) it.isRouter = false;
        } else if (it.type != "WiFi" && knownRouters.count(id) == 0) {
            it.isRouter = false;
        }
        
        // V2.4.5: Store WiFi channel for frequency detection (1-13 = 2.4 GHz, 36+ = 5 GHz)
        if (type == "WiFi" && wifiChannel > 0) {
            it.wifiChannel = wifiChannel;
        }
        
        // Update hitCount and check for 12-hour reset
        const unsigned long TWELVE_HOURS_MS = 43200000UL;
        unsigned long timeSinceFirstSeen = safeTimeDiff(now, it.firstSeen);
        if (timeSinceFirstSeen > TWELVE_HOURS_MS) {
            // Reset after 12 hours
            it.firstSeen = now;
            it.hitCount = 1;
            it.encounterCount = 1;  // Reset encounters too
        } else {
            it.hitCount++;
        }
        
        // Update GPS-based tracking if GPS is valid
        // Update distance whenever device is detected (not just when we're moving)
        // This allows tracking device movement even when we're stationary
        if (gpsValid) {
            if (it.lastLat != 0.0 && it.lastLon != 0.0) {
                double d = TinyGPSPlus::distanceBetween(
                    it.lastLat, it.lastLon, currentLat, currentLon);
                
                // Update distance if it changed by more than minimum threshold
                // This prevents tiny GPS jitter from accumulating
                if (d > MIN_DISTANCE_M) {
                    it.totalDist += d;
                    it.needsSave = true;
                }
            }
            
            // Always update last known position when GPS is valid
            it.lastLat = currentLat;
            it.lastLon = currentLon;
            it.locLastKnown = false;
            if (rememberTrackPoint(it, currentLat, currentLon, 0, true)) {
                it.needsSave = true;
                needsSaveFindings = true;
            }
        } else if (haveLastGoodFix && it.lastLat == 0.0) {
            it.lastLat = lastGoodLat;
            it.lastLon = lastGoodLon;
            it.locLastKnown = true;
        }
        updateTravelAlert(id, it);
    } else {
        // New device - first encounter
        TrackingInfo newInfo;
        touchSeenTimestamps(newInfo, now);
        newInfo.lastRSSI = rssi;
        newInfo.lastLat = gpsValid ? currentLat : (haveLastGoodFix ? lastGoodLat : 0.0);
        newInfo.lastLon = gpsValid ? currentLon : (haveLastGoodFix ? lastGoodLon : 0.0);
        newInfo.locLastKnown = (!gpsValid && haveLastGoodFix);
        newInfo.totalDist = 0.0;
        newInfo.type = type;
        newInfo.name = name;
        newInfo.isRouter = isWifiHit && isR;
        newInfo.needsSave = true;       // new device must hit SD
        needsSaveFindings = true;
        newInfo.firstSeen = now;
        newInfo.hitCount = 1;
        // Encounter fields
        newInfo.encounterCount = 1;
        newInfo.lastEncounterStart = now;
        newInfo.lastEncounterEnd = 0;
        newInfo.encounterLat = gpsValid ? currentLat : 0.0;
        newInfo.encounterLon = gpsValid ? currentLon : 0.0;
        if (gpsValid || haveLastGoodFix) {
            rememberTrackPoint(newInfo, newInfo.lastLat, newInfo.lastLon, 0, true);
        }
        newInfo.minRSSI = rssi;
        newInfo.maxRSSI = rssi;
        // V2.4.5: WiFi channel for frequency detection
        if (type == "WiFi" && wifiChannel > 0) {
            newInfo.wifiChannel = wifiChannel;
        }
        // V2.4.5: Persistence Score fields
        newInfo.persistenceScore = 0.0;
        newInfo.timeWindow1 = true;  // Currently seen
        newInfo.timeWindow2 = false;
        newInfo.timeWindow3 = false;
        newInfo.windowUpdateTime = now;
        newInfo.rssiSum = rssi;
        newInfo.rssiSumSq = (long)rssi * rssi;
        newInfo.rssiSampleCount = 1;
        newInfo.appearanceCount = 1;
        
        potentialFollowers[id] = newInfo;
        updateTravelAlert(id, potentialFollowers[id]);
    }
}

// --- 5. UI ---
void sendRootStyles() {
    // Stream CSS from flash — do NOT return String (heap peak caused black SoftAP page).
    server.sendContent(F(
        "<style>"
        "body{font-family:sans-serif;background:#0d0d0d;color:#eee;padding:10px;text-align:center;margin:0;}"
        ".top-bar{display:flex;flex-direction:row;justify-content:space-between;align-items:center;padding:8px 12px;background:#111;border-bottom:1px solid #333;}"
        ".header-title{font-weight:bold;color:#4caf50;text-shadow:0 0 10px #4caf50,0 0 20px #4caf50,0 0 30px #2e7d32;letter-spacing:2px;}"
        ".status-group{display:flex;flex-direction:row;gap:8px;align-items:center;flex-wrap:nowrap;} "
        ".status-icons{display:flex;gap:3px;align-items:center;flex-shrink:0;} "
        ".settings-group{display:flex;flex-direction:column;gap:4px;align-items:center;flex-shrink:0;min-width:60px;} "
        ".stat-icon{font-size:1.1em; filter:grayscale(100%); transition:0.5s;} "
        ".icon-ok{filter:grayscale(0%); color:#4caf50;} "
        ".icon-invalid{filter:grayscale(0%); color:#ff9800;} "
        ".sd-text{font-size:0.7em; font-weight:bold; color:#b71c1c;} "
        ".sd-ok{color:#2e7d32;}"
        ".bat-text{font-size:0.7em; font-weight:bold; color:#888;} "
        ".bat-ok{color:#2e7d32;} .bat-mid{color:#ff9800;} .bat-low{color:#f44336;}"
    ));
    server.sendContent(F(
        ".nav{display:flex;gap:5px;margin:12px 0;justify-content:center;}"
        ".nav-btn{padding:10px 5px; border-radius:6px; background:#222; color:white; text-decoration:none; font-weight:bold; border:1px solid #444; font-size:0.7em; flex:1;}"
        ".btn-active{background:#2e7d32; border-color:#4caf50;}"
        ".card{background:#1a1a1a;padding:12px;margin:8px auto;border-radius:10px;text-align:left;max-width:500px;border-left:8px solid #333;position:relative;overflow:hidden;}"
        ".wifi-border{border-left-color:#ff5252;} "
        ".ble-border{border-left-color:#00bcd4;} "
        ".white-border{border-left-color:#42a5f5;} "
        ".router-border{border-left-color:#4caf50;}"
        ".chk-box{position:absolute;right:12px;top:50%;transform:translateY(-50%) scale(1.4);z-index:10;}"
        ".radar{width:120px;height:120px;position:relative;margin:10px auto;border:2px solid #4caf50;border-radius:50%;background:#001a00;overflow:hidden;}"
        ".rdrwrap{display:flex;align-items:center;justify-content:center;gap:16px;margin:10px auto;}"
        ".dev-counts{display:flex;flex-direction:column;gap:8px;min-width:72px;font-size:0.95em;line-height:1.2;color:#aaa;text-align:left;}"
        ".dev-counts b{color:#eee;font-size:1.2em;}"
        ".r-circle{position:absolute;top:50%;left:50%;transform:translate(-50%,-50%);border:1px solid #4caf5044;border-radius:50%;}"
        ".r-cross-v{position:absolute;top:0;left:50%;width:1px;height:100%;background:#4caf5044;}"
        ".r-cross-h{position:absolute;top:50%;left:0;width:100%;height:1px;background:#4caf5044;}"
        ".sweep{position:absolute;top:50%;left:50%;width:50%;height:2px;background:linear-gradient(90deg,#4caf50,transparent);transform-origin:0 50%;animation:rot 3s linear infinite;} "
        "@keyframes rot{from{transform:rotate(0deg);}to{transform:rotate(360deg);}}"
        ".blip{position:absolute;width:8px;height:8px;background:#fff;border-radius:50%;box-shadow:0 0 10px #fff;z-index:9;animation:f 6s forwards;} "
        "@keyframes f{0%{opacity:1;} 100%{opacity:0; transform:scale(0.5);}} "
        "@keyframes blink{0%,100%{opacity:1;} 50%{opacity:0.5;}}"
        "@keyframes blink-alert{0%,50%{opacity:1;} 51%,100%{opacity:0.3;}}"
        ".blink-slow{animation:blink-alert 1.5s infinite;}"
        ".blink-medium{animation:blink-alert 1.0s infinite;}"
        ".blink-fast{animation:blink-alert 0.5s infinite;}"
        ".score-badge{position:absolute;top:8px;right:50px;font-size:0.75em;font-weight:bold;padding:2px 8px;border-radius:10px;}"
        ".rssi-bar{height:8px; background:#444; border-radius:4px; margin:8px 0; overflow:hidden; width:80%;} "
        ".rssi-fill{height:100%; transition: 0.5s;}"
        "</style>"
    ));
}

void handleGetData() {
    bumpHttpPriority();  // brief scan suppress across SPA polls (not SoftAP listen block)
    // Check client connection before starting
    if (!server.client().connected()) {
        return;
    }
    
    String type = server.arg("type");
    
    // STREAMING: Send response in chunks to prevent heap fragmentation
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.sendHeader("Pragma", "no-cache");
    server.sendHeader("Expires", "0");
    server.send(200, "text/html", "");
    
    // Check connection after send
    if (!server.client().connected()) return;
    
    // Status header format:
    // Main: SD|GPS_SAT|GPS_VALID|TIME_SET|MAC_LIST|FILTER_STATE|DEAUTH_COUNT|DEAUTH_ALARM|CARDS|
    // White/Router: SD|GPS_SAT|GPS_VALID|TIME_SET|||||CARDS|
    struct tm timeinfo;
    bool timeSet = getLocalTime(&timeinfo) && (timeinfo.tm_year + 1900 >= 2024);
    
    String header = "";
    header += String(sdReady ? "1" : "0");
    header += "|";
    // sat-count: always show module sat number when NMEA works (do NOT hide behind "Phone").
    if (gpsRxTxSwapped) {
        header += "RX/TX!";
    } else if (gpsBaudConfirmed && gpsModuleDetected) {
        // Serial: solid NMEA + clock OK can still be sats=0/loc=0 until outdoor fix.
        uint8_t nSat = gps.satellites.isValid() ? (uint8_t)gps.satellites.value() : 0;
        bool hasLoc = gps.location.isValid() && gps.location.age() < 10000UL;
        if (nSat > 0) {
            header += String(nSat);
        } else if (hasLoc) {
            header += "Fix";
        } else {
            header += "acq";  // acquiring — not "dead GPS"
        }
    } else if (!gpsBaudConfirmed && !gpsAutoBaudDone &&
               (gpsBaudIndex > 0 || gps.charsProcessed() > 0 || gpsBaudChangePending)) {
        header += "Auto";  // UART noise / baud hunt (not silent Init)
    } else if (!gpsAutoBaudDone) {
        header += "Init";
    } else if (gpsSource == GPS_SOURCE_PHONE || gpsSource == GPS_SOURCE_BOTH) {
        header += "Phone";
    } else {
        header += "NoGPS";
    }
    header += "|";
    // GPS OK/FAIL = do we have a usable fix right now (phone and/or device)
    header += String(gpsValid ? "1" : "0");
    header += "|";
    header += String(timeSet ? "1" : "0");
    header += "|";

    auto typeIsWifi = [](const String& t) -> bool {
        String u = t;
        u.toUpperCase();
        return u.indexOf("WIFI") >= 0;
    };
    auto typeIsBle = [](const String& t) -> bool {
        String u = t;
        u.toUpperCase();
        return u == "BLE";
    };
    // Whitelist stays off main. Travel alerts (level≥1) always on main — FILTER does not hide them.
    auto passesMainFilter = [&](const String& id, const TrackingInfo& info) -> bool {
        if (whitelistHit(id)) return false;
        if (info.alertLevel >= 1) return true;
        // Smart glasses stay visible even with a random address - FILTER must not hide them.
        if (info.name.indexOf("[GLASSES]") >= 0) return true;
        // SoftAP TCP: skip name-set walk while phone is on AP (heap death in Serial).
        if (WiFi.softAPgetStationNum() == 0 && info.name.length() > 0 &&
            !whitelistNameHide.empty()) {
            String n = info.name;
            n.trim();
            if (n.length() > 0 && n != "Unknown" && n != "Unnamed" &&
                whitelistNameHide.count(n) > 0) return false;
        }
        if (!filterEnabled) return true;
        if (knownRouters.count(id) > 0) return false;
        bool wifi = typeIsWifi(info.type);
        if (!wifi && info.name.length() == 0) return false;
        if (!wifi && isRandomized(id)) return false;
        return true;
    };

    // Counts = all filtered finds in RAM. List aims to show the same (whitelist → WHITE page only).
    int cntWifi = 0, cntBle = 0;
    for (auto const& pf : potentialFollowers) {
        if (type == "white" || type == "router" || type == "ble" || type == "randomized") {
            if (typeIsBle(pf.second.type)) cntBle++;
            else if (typeIsWifi(pf.second.type)) cntWifi++;
        } else {
            if (!passesMainFilter(pf.first, pf.second)) continue;
            if (typeIsBle(pf.second.type)) cntBle++;
            else if (typeIsWifi(pf.second.type)) cntWifi++;
        }
    }
    // SoftAP-safe card ceiling — Serial: GET / + cards left minFree≈300–1700.
    int MAX_CARDS = cntWifi + cntBle;
    if (MAX_CARDS < 1) MAX_CARDS = 1;
    if (MAX_CARDS > MAX_DEVICES_IN_RAM) MAX_CARDS = MAX_DEVICES_IN_RAM;
    if (WiFi.softAPgetStationNum() > 0) {
        // Cards are streamed one at a time (~1 kB each), so a fixed 4 was needlessly tight.
        // The cap follows free memory; the loop also aborts if memory runs out mid-list.
        const uint32_t h = ESP.getFreeHeap();
        const uint32_t mb = ESP.getMaxAllocHeap();
        int capWithPhone = 4;
        if (h > 44000UL && mb > 14000UL) capWithPhone = 16;
        else if (h > 38000UL && mb > 12000UL) capWithPhone = 12;
        else if (h > 33000UL && mb > 10000UL) capWithPhone = 9;
        else if (h > 29000UL && mb > 8000UL) capWithPhone = 6;
        if (MAX_CARDS > capWithPhone) MAX_CARDS = capWithPhone;
    }
    if (ESP.getFreeHeap() < 32000UL || ESP.getMaxAllocHeap() < 10000UL) {
        if (MAX_CARDS > 6) MAX_CARDS = 6;
    }
    if (ESP.getFreeHeap() < 25000UL || ESP.getMaxAllocHeap() < 8000UL) {
        if (MAX_CARDS > 4) MAX_CARDS = 4;
    }

    // MAC list for radar (only main view)
    if (type == "main") {
        String macs = "";
        int count = 0;
        for (auto const& pair : potentialFollowers) {
            if (!server.client().connected()) break;
            if (!passesMainFilter(pair.first, pair.second)) continue;
                if (macs.length() > 0) macs += ",";
                macs += pair.first;
                count++;
                if (count >= 50) break;
        }
        header += macs;
        header += "|";
        header += String(filterEnabled ? "1" : "0");
        header += "|";
        header += String(cntWifi);
        header += "|";
        header += String(cntBle);
        header += "|";
    } else {
        header += "||";
        header += String(cntWifi);
        header += "|";
        header += String(cntBle);
        header += "|";
    }
    
    // Send header immediately
    server.sendContent(header);
    header = "";  // Free memory
    
    // Check connection after sending header
    if (!server.client().connected()) return;

    // STREAMING: Send device cards one by one to prevent heap fragmentation
    int cardCount = 0;
    
    // For whitelist and router views, also include devices that might not be in potentialFollowers yet
    // Create a set to track already shown devices to avoid duplicates
    std::set<String> shownDevices;
    
    // Scores update in loop() — not here (heap + SoftAP TCP during /get_data)
    
    // REMOVED: loadAllFindings() call from handleGetData() - it was causing page navigation lag
    // SD card reloading is now handled in loop() background task to avoid blocking HTTP responses
    
    // Cached light sort keys (avoid copying full TrackingInfo + coordinate vectors)
    struct DeviceSortKey {
        String id;
        uint8_t alert = 0;
        float score = 0;
        int hitCount = 0;
        unsigned long lastSeen = 0;
    };
    static std::vector<DeviceSortKey> sortedKeys;
    static unsigned long lastSortTime = 0;
    const unsigned long SORT_CACHE_MS = 45000;
    unsigned long now = millis();
    if (clearGetDataCache) {
        sortedKeys.clear();
        clearGetDataCache = false;
        lastSortTime = 0;
    }
    const bool skipHeavySort = (WiFi.softAPgetStationNum() > 0) ||
        (ESP.getFreeHeap() < 28000UL) || (ESP.getMaxAllocHeap() < 8000UL);
    auto alertFirst = [](const DeviceSortKey& a, const DeviceSortKey& b) {
        if (a.alert != b.alert) return a.alert > b.alert;
        int levelA = getPersistenceLevel(a.score);
        int levelB = getPersistenceLevel(b.score);
        if (levelA != levelB) return levelA > levelB;
        if (a.hitCount != b.hitCount) return a.hitCount > b.hitCount;
        return a.lastSeen > b.lastSeen;
    };
    if (skipHeavySort) {
        // SoftAP-safe: rebuild each poll — alert level only (N is small).
        sortedKeys.clear();
        sortedKeys.reserve(potentialFollowers.size());
        for (const auto& p : potentialFollowers) {
            DeviceSortKey k;
            k.id = p.first;
            k.alert = p.second.alertLevel;
            k.lastSeen = p.second.lastSeen;
            sortedKeys.push_back(k);
        }
        // Alarms first, then most recent. Without lastSeen the order was MAC order,
        // so a truncated list always showed the same devices.
        std::sort(sortedKeys.begin(), sortedKeys.end(),
            [](const DeviceSortKey& a, const DeviceSortKey& b) {
                if (a.alert != b.alert) return a.alert > b.alert;
                return a.lastSeen > b.lastSeen;
            });
        lastSortTime = now;
    } else if (sortedKeys.size() != potentialFollowers.size() ||
               (now - lastSortTime >= SORT_CACHE_MS)) {
        sortedKeys.clear();
        sortedKeys.reserve(potentialFollowers.size());
        for (const auto& p : potentialFollowers) {
            DeviceSortKey k;
            k.id = p.first;
            k.alert = p.second.alertLevel;
            k.score = p.second.persistenceScore;
            k.hitCount = p.second.hitCount;
            k.lastSeen = p.second.lastSeen;
            sortedKeys.push_back(k);
        }
        std::sort(sortedKeys.begin(), sortedKeys.end(), alertFirst);
        lastSortTime = now;
    }
    
    // First, show devices from sorted key list (lookup live TrackingInfo)
    for (const auto& key : sortedKeys) {
        if (cardCount >= MAX_CARDS) break;
        // The first 4 always; after that only as long as the heap holds.
        if (cardCount >= 4 && (ESP.getFreeHeap() < 26000UL || ESP.getMaxAllocHeap() < 6000UL)) break;
        auto fit = potentialFollowers.find(key.id);
        if (fit == potentialFollowers.end()) continue;
        const auto& pair = *fit;
        
        String id = pair.first;
        bool isW = whitelistHit(id);
        bool isR = (pair.second.isRouter || knownRouters.count(id) > 0);
        bool show = false;

        if (type == "white") {
            show = isW;
        } else if (type == "router") {
            String typeUpper = pair.second.type;
            typeUpper.toUpperCase();
            bool isWifiType = (typeUpper.indexOf("WIFI") >= 0);
            show = isR && !isW && isWifiType;  // Routers page = WiFi APs only
        } else if (type == "randomized") {
            // Show only randomized MAC addresses, but not if whitelisted
            show = isRandomized(id) && !isW;
        } else if (type == "ble") {
            // Show ONLY BLE devices - exclude WiFi explicitly
            String typeUpper = pair.second.type;
            typeUpper.toUpperCase();
            bool isBleType = (typeUpper == "BLE");
            bool isWifiType = (typeUpper == "WIFI" || typeUpper.indexOf("WIFI") >= 0);
            show = isBleType && !isWifiType && !isW && !isR;
        } else {  // main view
            show = passesMainFilter(id, pair.second);
        }

        // No BLE/WiFi slot reservation — list must match find counts (WiFi:N / BLE:M).

        if (show) {
            shownDevices.insert(id);
            
            String tC = (pair.second.type == "BLE") ? " ble-border" : " wifi-border";
            if (isR) tC = " router-border";
            // Whitelist devices keep their own type color (no longer blue)
            
            int rssi = constrain(pair.second.lastRSSI, -100, -40);
            int rP = map(rssi, -100, -40, 5, 100);
            int hue = map(rP, 0, 100, 120, 0);

            String displayName = pair.second.name;
            if (pair.second.type == "BLE") {
                displayName = resolveBleDisplayName(pair.second, id);
            } else if (displayName.length() == 0) {
                displayName = getManufacturerInternal(id);
                if (displayName.length() == 0) displayName = "Unnamed";
            }
            if (isW) {
                auto wsn = whitelistSavedName.find(id);
                if (wsn != whitelistSavedName.end() && wsn->second.length() > 0 &&
                    (displayName.length() == 0 || displayName == "Unnamed" || displayName == "Unknown" ||
                     displayName == "Whitelisted Device")) {
                    displayName = wsn->second;
                }
            }
            
            // Calculate time since last seen (overflow-safe)
            unsigned long secsAgo = safeTimeDiff(millis(), pair.second.lastSeen) / 1000;
            String lastSeenStr;
            if (secsAgo < 60) {
                lastSeenStr = String(secsAgo) + "s";
            } else if (secsAgo < 3600) {
                lastSeenStr = String(secsAgo / 60) + "m";
            } else if (secsAgo < 86400) {
                unsigned long hours = secsAgo / 3600;
                unsigned long mins = (secsAgo % 3600) / 60;
                lastSeenStr = String(hours) + "h " + String(mins) + "m";
            } else {
                unsigned long days = secsAgo / 86400;
                unsigned long hours = (secsAgo % 86400) / 3600;
                lastSeenStr = String(days) + "d " + String(hours) + "h";
            }
            
    // FOLLOW WARNING LOGIC (encounter-based)
            // V2.MAP1: Calculate persistence level for map button
            int persistLevel = getPersistenceLevel(pair.second.persistenceScore);
            
            // V8: the card warning comes from the alarm logic, not from a hit counter.
            // The old hits/min plus 7-step scoring turned every nearby device into a
            // STALKER. Spec V8_HALYTYS.txt item 4 replaces it with two patterns.
            int warningLevel = 0;
            String warningText = "";

            if (type == "main") {
                if (pair.second.alertLevel >= 1) {
                    warningLevel = (int)pair.second.alertLevel;
                    if (pair.second.alertLevel >= 3) warningText = "CONFIRMED";
                    else if (pair.second.alertReason == 2) warningText = "AGAIN";
                    else warningText = "ALONG";
                } else if (pair.second.alertReason == 6) {
                    warningLevel = -1;
                    warningText = "OWN DEVICE";
                } else if (pair.second.alertReason == 4) {
                    warningLevel = -1;
                    warningText = "PLACE";
                } else {
                    // Seen for a long time and staying put is scenery, not a threat.
                    unsigned long minsSinceFirst = (safeTimeDiff(millis(), pair.second.firstSeen) / 1000) / 60;
                    if (minsSinceFirst > 120) {
                        int hits = pair.second.hitCount;
                        int rssiRange = pair.second.maxRSSI - pair.second.minRSSI;
                        float rssiDistance = 0.0f;
                        if (pair.second.type == "BLE") {
                            rssiDistance = estimateBleDistance(pair.second.lastRSSI);
                        } else if (pair.second.type == "WiFi") {
                            rssiDistance = estimateWifiDistance(pair.second.lastRSSI, pair.second.wifiChannel, pair.second.name);
                        }
                        bool isStatic;
                        if (rssiDistance > 30.0f) isStatic = (hits > 3);
                        else if (rssiDistance > 0.0f) isStatic = (hits > 10 && rssiRange < 15);
                        else isStatic = (hits > 5);
                        if (isStatic) {
                            warningLevel = -1;
                            warningText = "STATIC ";
                            warningText += String(hits);
                            warningText += "x/";
                            warningText += String(minsSinceFirst / 60);
                            warningText += "h";
                        }
                    }
                }
            }

            // Warning colors
            String warningColor = "";
            String warningGlow = "";
            if (warningLevel == 3) {
                warningColor = "#d32f2f";  // Red
                warningGlow = "0 0 15px #d32f2f";
            } else if (warningLevel == 2) {
                warningColor = "#ff5722";  // Orange
                warningGlow = "0 0 12px #ff5722";
            } else if (warningLevel == 1) {
                warningColor = "#ffc107";  // Yellow
                warningGlow = "0 0 8px #ffc107";
            } else if (warningLevel == -1) {
                warningColor = "#607d8b";  // Gray (blue-gray)
                warningGlow = "none";      // No glow for static
            }

            // STREAMING: Build card in small buffer, send immediately
            String card = "";
            card.reserve(1024);  // Pre-allocate to reduce fragmentation
            
            // Card with warning style if needed
            if (warningLevel > 0 || warningLevel == -1) {
                card += "<div class='card";
                card += tC;
                card += "' style='border-color:";
                card += warningColor;
                if (warningLevel > 0) {
                    card += "; box-shadow:";
                    card += warningGlow;
                }
                card += ";'>";
            } else {
                card += "<div class='card";
                card += tC;
                card += "'>";
            }
            card += "<input type='checkbox' name='ids' value='";
            card += id;
            card += "' class='chk-box'>";
            
            // Warning header if applicable
            if (warningLevel > 0 || warningLevel == -1) {
                const char* icon;
                const char* animation;
                if (warningLevel == 3) {
                    icon = "&#128680;";
                    animation = "animation:blink 0.5s infinite;";
                } else if (warningLevel == 2) {
                    icon = "&#9888;";
                    animation = "animation:blink 1s infinite;";
                } else if (warningLevel == 1) {
                    icon = "&#128065;";
                    animation = "animation:blink 1.5s infinite;";
                } else {
                    icon = "&#128205;";
                    animation = "";
                }
                card += "<div style='background:";
                card += warningColor;
                card += "; color:#fff; padding:4px 8px; margin:-12px -12px 8px -12px; border-radius:8px 8px 0 0; font-weight:bold; ";
                card += animation;
                card += "'>";
                card += icon;
                card += " ";
                card += warningText;
                card += "</div>";
            }
            
            card += "<b>[";
            card += (type == "router") ? String("WiFi") : pair.second.type;
            card += "] ";
            card += displayName;
            card += "</b><br><small style='font-family:monospace; color:#aaa;'>";
            card += id;
            // Show vendor/OUI name if available (for both BLE and WiFi)
            String vendorName = getManufacturerInternal(id);
            if (vendorName.length() > 0) {
                card += " <span style='color:#ffeb3b;'>(";
                card += vendorName;
                card += ")</span>";
            }
            vendorName = "";  // Clear vendorName immediately after use
            vendorName.reserve(0);  // Release reserved memory
            card += "</small>";
            
            // RSSI bar + RSSI-based distance estimate
            float estDistMain = 0.0f;
            String estDistStrMain = "N/A";
            estDistStrMain.reserve(16);  // Pre-allocate for distance string
            if (pair.second.type == "BLE") {
                estDistMain = estimateBleDistance(pair.second.lastRSSI);
                estDistStrMain = formatDistance(estDistMain);
            } else if (pair.second.type == "WiFi") {
                estDistMain = estimateWifiDistance(pair.second.lastRSSI, pair.second.wifiChannel, pair.second.name);
                estDistStrMain = formatDistance(estDistMain);
            }

            card += "<div class='rssi-bar'><div class='rssi-fill' style='width:";
            card += String(rP);
            card += "%; background:hsl(";
            card += String(hue);
            card += ",80%,50%);'></div></div>";
            card += "<div style='font-size:0.75em; color:#ccc; margin-top:2px;'>RSSI dist: ~";
            card += estDistStrMain;
            card += "</div>";
            
            // Info grid
            card += "<div style='display:grid; grid-template-columns:1fr 1fr; gap:4px; font-size:0.75em; color:#aaa; margin-top:6px;'>";
            card += "<span>RSSI: <b style='color:#fff;'>";
            card += String(pair.second.lastRSSI);
            card += " dBm</b></span><span>Seen: <b style='color:#fff;'>";
            card += lastSeenStr;
            card += " ago</b></span><span>Travel: <b style='color:#4caf50;'>";
            card += String(pair.second.totalDist, 0);
            card += " m</b></span><span>Hits: <b style='color:#888;'>";
            card += String(pair.second.hitCount);
            card += "</b></span>";
            
            // Encounter count
            const char* encColor = (pair.second.encounterCount >= 3) ? "#ff5722" : 
                              (pair.second.encounterCount >= 2) ? "#ffc107" : "#4caf50";
            card += "<span style='grid-column:1/3;'>Encounters: <b style='color:";
            card += encColor;
            card += ";'>";
            card += String(pair.second.encounterCount);
            card += "</b> (RSSI ";
            card += String(pair.second.minRSSI);
            card += " to ";
            card += String(pair.second.maxRSSI);
            card += ")</span>";
            
            // GPS coordinates — clickable Google Maps link (PC + phone browser)
            if (pair.second.lastLat != 0.0 && pair.second.lastLon != 0.0) {
                card += "<span style='grid-column:1/3;'>GPS: <a href='";
                card += googleMapsPointUrl(pair.second.lastLat, pair.second.lastLon);
                card += "' target='_blank' rel='noopener' style='color:#42a5f5;font-weight:bold;'>";
                card += String(pair.second.lastLat, 5);
                card += ", ";
                card += String(pair.second.lastLon, 5);
                card += "</a></span>";
            }
            
            // BLE-specific data: Service UUIDs
            if (pair.second.serviceUUIDs.length() > 0) {
                card += "<span style='grid-column:1/3;'>UUID: <b style='color:#9c27b0;font-size:0.9em;'>";
                card += pair.second.serviceUUIDs;
                card += "</b></span>";
            }
            
            // BLE-specific data: Manufacturer ID and Data
            if (pair.second.manufacturerId > 0) {
                card += "<span style='grid-column:1/3;'>MFG: <b style='color:#ff9800;'>";
                uint16_t mfgId = pair.second.manufacturerId;
                const char* mfgCo = getBleMfgCompany(mfgId);
                if (mfgCo) {
                    card += mfgCo;
                } else {
                    char hexId[7];
                    snprintf(hexId, sizeof(hexId), "0x%04X", mfgId);
                    card += hexId;
                }
                card += "</b>";
                if (pair.second.manufacturerData.length() > 4) {
                    card += " <small style='color:#666;'>";
                    card += pair.second.manufacturerData.substring(4, min(24, (int)pair.second.manufacturerData.length()));
                    card += "...</small>";
                }
                card += "</span>";
            }
            
            // Point URL only in /get_data — full /dir/ route Strings fragment heap and kill SoftAP.
            // An alarming device always gets a link when a coordinate exists, not only at high persistence.
            if ((persistLevel >= 5 || pair.second.alertLevel >= 1) &&
                (pair.second.lastLat != 0.0 && pair.second.lastLon != 0.0)) {
                card += "<span style='grid-column:1/3; margin-top:8px; display:flex; gap:6px; flex-wrap:wrap;'>";
                card += "<a href='";
                card += googleMapsPointUrl(pair.second.lastLat, pair.second.lastLon);
                card += "' target='_blank' rel='noopener' style='padding:6px 12px; background:#4caf50; color:#fff; text-decoration:none; border-radius:4px; font-size:0.8em; font-weight:bold;'>Google Maps</a>";
                card += "<a href='/device_map?id=";
                card += id;
                card += "' style='padding:6px 12px; background:#1565c0; color:#fff; text-decoration:none; border-radius:4px; font-size:0.8em; font-weight:bold;'>Offline Map</a>";
                card += "</span>";
            }
            
            card += "</div></div>";
            
            // STREAM: Send card immediately, free memory
            // Check connection before sending
            if (!server.client().connected()) break;
            server.sendContent(card);
            // Clear all String objects immediately to free memory
            card = "";
            card.reserve(0);  // Release reserved memory
            estDistStrMain = "";
            estDistStrMain.reserve(0);  // Release reserved memory
            
            cardCount++;
            
            // No mid-stream flush — SoftAP TCP is faster as larger MTU bursts
            if (cardCount % 5 == 0) {
                if (!server.client().connected()) break;
                yield();
            }
        }
    }
    
    // REMOVED: Redundant second iteration for sub-pages (white/router/randomized/ble)
    // First loop above already handles all page types and adds items to shownDevices
    // This second pass was iterating ALL devices again just to skip everything = wasted CPU

    
    // Also show devices from whitelist/knownRouters that aren't in potentialFollowers (OPTIMIZED: skip slow lookups)
        // For BLE and RANDOM pages, also check all potentialFollowers for devices that match criteria
        // even if they were removed from map (re-add them temporarily for display)
        if (type == "white" || type == "router" || type == "ble" || type == "randomized") {
            const std::set<String>* sourceList = nullptr;
            if (type == "white") {
                sourceList = &whitelist;
            } else if (type == "router") {
                sourceList = &knownRouters;
            } else if (type == "ble" || type == "randomized") {
                // For BLE and RANDOM, we need to check all devices that match criteria
                // even if they're not in potentialFollowers anymore
                // We'll handle this by checking SD card data or keeping them in a separate list
                // For now, skip this section for BLE/RANDOM as they're already handled above
                sourceList = nullptr;
            }
            
            if (sourceList != nullptr) {
            
            for (auto const& id : *sourceList) {
                if (cardCount >= MAX_CARDS) break;
                if (cardCount >= 4 && (ESP.getFreeHeap() < 26000UL || ESP.getMaxAllocHeap() < 6000UL)) break;
                if (shownDevices.count(id) > 0) continue;  // Skip if already shown
                
                shownDevices.insert(id);
                
                // Try to get info from potentialFollowers (fast lookup)
                String displayName = "";
                String deviceType = "Unknown";
                int rssi = -100;
                double totalDist = 0.0;
                bool isDetected = false;
                int hitCount = 0;
                double lastLat = 0.0, lastLon = 0.0;
                String lastSeenStr = "N/A";
                
                auto it = potentialFollowers.find(id);
                if (it != potentialFollowers.end()) {
                    const TrackingInfo& info = it->second;
                    displayName = info.name;
                    deviceType = info.type;
                    rssi = info.lastRSSI;
                    totalDist = info.totalDist;
                    isDetected = (info.lastSeen > 0 && safeTimeDiff(millis(), info.lastSeen) < 300000);
                    hitCount = info.hitCount;
                    lastLat = info.lastLat;
                    lastLon = info.lastLon;
                    
                    unsigned long secsAgo = safeTimeDiff(millis(), info.lastSeen) / 1000;
                    if (secsAgo < 60) {
                        lastSeenStr = String(secsAgo) + "s";
                    } else if (secsAgo < 3600) {
                        lastSeenStr = String(secsAgo / 60) + "m";
                    } else if (secsAgo < 86400) {
                        unsigned long hours = secsAgo / 3600;
                        unsigned long mins = (secsAgo % 3600) / 60;
                        lastSeenStr = String(hours) + "h " + String(mins) + "m";
                    } else {
                        unsigned long days = secsAgo / 86400;
                        unsigned long hours = (secsAgo % 86400) / 3600;
                        lastSeenStr = String(days) + "d " + String(hours) + "h";
                    }
                }
                if (type == "white") {
                    auto wsn = whitelistSavedName.find(id);
                    if (wsn != whitelistSavedName.end() && wsn->second.length() > 0 &&
                        (displayName.length() == 0 || displayName == "Unknown" || displayName == "Unnamed")) {
                        displayName = wsn->second;
                    }
                    auto wst = whitelistSavedType.find(id);
                    if (wst != whitelistSavedType.end() && wst->second.length() > 0 &&
                        (deviceType.length() == 0 || deviceType == "Unknown")) {
                        deviceType = wst->second;
                    }
                }
                
                if (displayName.length() == 0) {
                    if (type == "router") {
                        displayName = "Router";
                    } else {
                        displayName = "Whitelisted Device";
                    }
                }
                
                if (type == "router") {
                    deviceType = "WiFi";
                }
                
                String tC;
                if (type == "white") {
                    if (deviceType == "BLE") tC = " ble-border";
                    else if (deviceType == "WiFi") tC = " wifi-border";
                    else tC = " white-border";
                } else {
                    tC = " router-border";
                }
                
                // STREAMING: Build and send card immediately
                String card = "";
                card.reserve(768);
                card += "<div class='card";
                card += tC;
                card += "'><input type='checkbox' name='ids' value='";
                card += id;
                card += "' class='chk-box' onclick='up=false;'><b>[";
                card += deviceType;
                card += "] ";
                card += displayName;
                card += "</b><br><small style='font-family:monospace; color:#aaa;'>";
                card += id;
                card += "</small>";
                
                // V2.4.5: Calculate estimated distance based on device type
                float estimatedDist2 = 0.0f;
                String distStr2 = "N/A";
                if (deviceType == "BLE") {
                    estimatedDist2 = estimateBleDistance(rssi);
                    distStr2 = formatDistance(estimatedDist2);
                } else if (deviceType == "WiFi") {
                    // Get WiFi channel from potentialFollowers if available
                    int wifiCh = 0;
                    String wifiName = "";
                    auto it = potentialFollowers.find(id);
                    if (it != potentialFollowers.end()) {
                        wifiCh = it->second.wifiChannel;
                        wifiName = it->second.name;
                    }
                    estimatedDist2 = estimateWifiDistance(rssi, wifiCh, wifiName);
                    distStr2 = formatDistance(estimatedDist2);
                }
                
                card += "<div style='display:grid; grid-template-columns:1fr 1fr; gap:4px; font-size:0.75em; color:#aaa; margin-top:6px;'>";
                card += "<span>RSSI: <b style='color:#fff;'>";
                card += String(rssi);
                card += " dBm</b></span><span>Est. Dist: <b style='color:#ff9800;'>";
                card += distStr2;
                card += "</b></span><span>Seen: <b style='color:#fff;'>";
                card += lastSeenStr;
                card += " ago</b></span><span>Travel: <b style='color:#4caf50;'>";
                card += String(totalDist, 0);
                card += " m</b></span><span>Hits: <b style='color:#ff9800;'>";
                card += String(hitCount);
                card += "</b></span>";
                
                if (!isDetected) {
                    card += "<span style='grid-column:1/3; color:#888;'>Status: <b>Loaded from SD</b></span>";
                } else {
                    card += "<span style='grid-column:1/3; color:#4caf50;'>Status: <b>Recently detected</b></span>";
                }
                
                if (lastLat != 0.0 && lastLon != 0.0) {
                    card += "<span style='grid-column:1/3;'>GPS: <a href='";
                    card += googleMapsPointUrl(lastLat, lastLon);
                    card += "' target='_blank' rel='noopener' style='color:#42a5f5;font-weight:bold;'>";
                    card += String(lastLat, 5);
                    card += ", ";
                    card += String(lastLon, 5);
                    card += "</a></span>";
                    card += "<span style='grid-column:1/3; margin-top:8px; display:flex; gap:6px; flex-wrap:wrap;'>";
                    card += "<a href='";
                    card += googleMapsPointUrl(lastLat, lastLon);
                    card += "' target='_blank' rel='noopener' style='padding:6px 12px; background:#4caf50; color:#fff; text-decoration:none; border-radius:4px; font-size:0.8em; font-weight:bold;'>Google Maps</a>";
                    card += "<a href='/device_map?id=";
                    card += id;
                    card += "' style='padding:6px 12px; background:#1565c0; color:#fff; text-decoration:none; border-radius:4px; font-size:0.8em; font-weight:bold;'>Offline Map</a>";
                    card += "</span>";
                }
                card += "</div></div>";
                
                // STREAM: Send card immediately, free memory
                // Check connection before sending
                if (!server.client().connected()) break;
                server.sendContent(card);
                // Clear all String objects immediately to free memory
                card = "";
                card.reserve(0);  // Release reserved memory
                distStr2 = "";
                distStr2.reserve(0);  // Release reserved memory
                
                cardCount++;
                
                if (cardCount % 5 == 0) {
                    if (!server.client().connected()) break;
                    yield();
                }
            }
        }
    }
    
    // STREAMING: Send end marker and close
    if (server.client().connected()) {
        server.sendContent("|");
        server.sendContent("");  // End chunked transfer
        server.client().flush();
        server.client().stop();
    }
    
    static uint8_t getDataLogN = 0;
    if ((++getDataLogN & 0x0F) == 0) {
        Serial.print("[HTTP] cards=");
        Serial.print(cardCount);
        Serial.print(" heap=");
        Serial.println(ESP.getFreeHeap());
    }
}

void handleRoot() {
    bumpHttpPriority();  // stop BLE/WiFi scan — SoftAP needs radio for page HTML
    // SoftAP HTML needs headroom. Do NOT evict on every soft heap dip (35–40 kB is normal
    // with client) — that + SD thrash dropped minFree to ~1 kB (Serial) then SoftAP died.
    if ((int)potentialFollowers.size() > MAX_DEVICES_IN_RAM || ESP.getFreeHeap() < 22000UL) {
        enforceDeviceLimit();
    }

    char pageTypeInit[12] = "main";
    {
        String uri = server.uri();
        Serial.print("[HTTP] GET ");
        Serial.print(uri);
        Serial.print(" heap=");
        Serial.print(ESP.getFreeHeap());
        Serial.print(" maxBlock=");
        Serial.println(ESP.getMaxAllocHeap());
        if (uri.indexOf("router_page") >= 0) strncpy(pageTypeInit, "router", sizeof(pageTypeInit) - 1);
        else if (uri.indexOf("whitelist_page") >= 0) strncpy(pageTypeInit, "white", sizeof(pageTypeInit) - 1);
        else if (uri.indexOf("randomized_page") >= 0) strncpy(pageTypeInit, "randomized", sizeof(pageTypeInit) - 1);
        else if (uri.indexOf("ble_page") >= 0) strncpy(pageTypeInit, "ble", sizeof(pageTypeInit) - 1);
    }

    if (!server.client().connected()) return;

    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.sendHeader("Pragma", "no-cache");
    server.sendHeader("Expires", "0");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/html", "");

    // Head + CSS from flash (no heap String)
    server.sendContent(F("<!DOCTYPE html><html><head><meta charset='UTF-8'>"));
    server.sendContent(F("<meta name='viewport' content='width=device-width, initial-scale=1'>"));
    server.sendContent(F("<meta http-equiv='Cache-Control' content='no-cache, no-store, must-revalidate'>"));
    server.sendContent(F("<meta http-equiv='Pragma' content='no-cache'>"));
    server.sendContent(F("<meta http-equiv='Expires' content='0'>"));
    server.sendContent(F("<meta name='mobile-web-app-capable' content='yes'>"));
    server.sendContent(F("<meta name='apple-mobile-web-app-capable' content='yes'>"));
    server.sendContent(F("<meta name='apple-mobile-web-app-status-bar-style' content='black-translucent'>"));
    server.sendContent(F("<meta name='theme-color' content='#000000'>"));
    server.sendContent(F("<meta name='apple-mobile-web-app-title' content='AFOSCA'>"));
    sendRootStyles();
    server.sendContent(F("</head><body>"));
    if (!server.client().connected()) return;

    // Top bar — stream F() pieces (SPA always builds full main chrome)
    server.sendContent(F("<div class='top-bar'><div class='header-title' style='display:flex; flex-direction:column; align-items:flex-start;'>"));
    server.sendContent(F("<div style='font-size:1.5em; line-height:1.2;'>AFOSCA</div>"));
    server.sendContent(F("<div style='font-size:0.6em; color:#888; margin-top:2px;'>V8 SoftAP<span id='pageSub'></span></div></div>"));
    server.sendContent(F("<div class='status-group' id='mainChrome'>"));
    server.sendContent(F("<div class='status-icons' style='display:flex; flex-direction:column; gap:4px; align-items:center; flex-shrink:0;'>"));
    if (sdReady) server.sendContent(F("<span id='sd-icon' class='sd-text sd-ok'>SD</span>"));
    else server.sendContent(F("<span id='sd-icon' class='sd-text'>SD</span>"));
    server.sendContent(F("<span id='bat-icon' class='bat-text'>--%</span>"));
    server.sendContent(F("<div style='display:flex; flex-direction:column; align-items:center; gap:2px;'>"));
    server.sendContent(F("<span id='gps-icon' class='stat-icon'>&#128752;<small id='sat-count'>0</small></span>"));
    server.sendContent(F("<small id='gps-debug' style='font-size:0.65em;color:#666;display:block;text-align:center;max-width:100px;'>Waiting...</small>"));
    server.sendContent(F("</div>"));
    server.sendContent(F("<button id='gpsLockBtn' onclick='toggleGpsLock()' class='nav-btn' style='padding:6px; font-size:1em; background:#333; border:1px solid #555; border-radius:4px; min-width:32px; min-height:32px; width:32px; height:32px; display:flex; align-items:center; justify-content:center;' title='Lock settings'>"));
    server.sendContent(F("<span id='gpsLockIcon'>"));
    server.sendContent(gpsSourceLocked ? F("&#128274;") : F("&#128275;"));
    server.sendContent(F("</span></button></div>"));

    server.sendContent(F("<div class='settings-group'>"));
    server.sendContent(F("<button id='timeBtn' onclick='showTimeDialog()' class='nav-btn' style='padding:6px 10px; font-size:0.7em; background:#333; border:1px solid #555; border-radius:4px; min-width:50px; min-height:32px; width:100%;'>TIME</button>"));

    server.sendContent(F("<select id='window3Select' onchange='setWindow3()' style='padding:6px 10px; font-size:0.7em; background:#333; color:#eee; border:1px solid #555; border-radius:4px; min-width:50px; min-height:32px; width:100%;'"));
    if (gpsSourceLocked) server.sendContent(F(" disabled"));
    server.sendContent(F(">"));
    server.sendContent(F("<option value='1800000'"));
    if (TIME_WINDOW_3_MS == TIME_WINDOW_3_DEFAULT) server.sendContent(F(" selected"));
    server.sendContent(F(">30min</option><option value='3600000'"));
    if (TIME_WINDOW_3_MS == TIME_WINDOW_3_1H) server.sendContent(F(" selected"));
    server.sendContent(F(">1h</option><option value='7200000'"));
    if (TIME_WINDOW_3_MS == TIME_WINDOW_3_2H) server.sendContent(F(" selected"));
    server.sendContent(F(">2h</option><option value='14400000'"));
    if (TIME_WINDOW_3_MS == TIME_WINDOW_3_4H) server.sendContent(F(" selected"));
    server.sendContent(F(">4h</option><option value='28800000'"));
    if (TIME_WINDOW_3_MS == TIME_WINDOW_3_8H) server.sendContent(F(" selected"));
    server.sendContent(F(">8h</option><option value='43200000'"));
    if (TIME_WINDOW_3_MS == TIME_WINDOW_3_12H) server.sendContent(F(" selected"));
    server.sendContent(F(">12h</option><option value='86400000'"));
    if (TIME_WINDOW_3_MS == TIME_WINDOW_3_24H) server.sendContent(F(" selected"));
    server.sendContent(F(">24h</option></select>"));

    server.sendContent(F("<select id='gpsSourceSelect' onchange='setGpsSource()' style='padding:6px 10px; font-size:0.7em; background:#333; color:#eee; border:1px solid #555; border-radius:4px; min-width:50px; min-height:32px; width:100%;'"));
    if (gpsSourceLocked) server.sendContent(F(" disabled"));
    server.sendContent(F(">"));
    server.sendContent(F("<option value='0'"));
    if (gpsSource == GPS_SOURCE_DEVICE) server.sendContent(F(" selected"));
    server.sendContent(F(">Device</option><option value='1'"));
    if (gpsSource == GPS_SOURCE_PHONE) server.sendContent(F(" selected"));
    server.sendContent(F(">Phone</option><option value='2'"));
    if (gpsSource == GPS_SOURCE_BOTH) server.sendContent(F(" selected"));
    server.sendContent(F(">Both</option></select></div></div></div>"));
    if (!server.client().connected()) return;

    server.sendContent(F("<div class='nav' id='topNav'>"));
    server.sendContent(F("<button type='button' class='nav-btn' onclick=\"switchPage('main')\">HOME</button>"));
    server.sendContent(F("<button type='button' class='nav-btn' style='background:#42a5f5;border-color:#1976d2;' onclick=\"switchPage('white')\">WHITE</button>"));
    server.sendContent(F("<button type='button' class='nav-btn' style='background:#4caf50;border-color:#2e7d32;' onclick=\"switchPage('router')\">ROUTERS</button>"));
    server.sendContent(F("<button type='button' class='nav-btn' style='background:#00bcd4;border-color:#006064;' onclick=\"switchPage('ble')\">BLE</button>"));
    server.sendContent(F("<button type='button' class='nav-btn' style='background:#9c27b0;border-color:#6a1b9a;' onclick=\"switchPage('randomized')\">RANDOM</button>"));
    server.sendContent(F("<button id='filterBtn' onclick='toggleFilter()' class='nav-btn "));
    if (filterEnabled) server.sendContent(F("btn-active"));
    server.sendContent(F("'>"));
    if (filterEnabled) server.sendContent(F("FILTER"));
    else server.sendContent(F("ALL"));
    server.sendContent(F("</button></div>"));

    server.sendContent(F("<div id='timeDialogOverlay' onclick='hideTimeDialog()' style='display:none; position:fixed; top:0; left:0; width:100%; height:100%; background:rgba(0,0,0,0.7); z-index:999;'></div>"));
    server.sendContent(F("<div id='timeDialog' style='display:none; position:fixed; top:50%; left:50%; transform:translate(-50%,-50%); background:#1a1a1a; padding:20px; border-radius:10px; border:2px solid #4caf50; z-index:1000; box-shadow:0 4px 20px rgba(0,0,0,0.5); min-width:280px;'>"));
    server.sendContent(F("<h3 style='margin-top:0; color:#4caf50;'>Set Date & Time</h3>"));
    server.sendContent(F("<input type='datetime-local' id='datetimeInput' style='padding:8px; width:100%; max-width:250px; background:#222; color:#eee; border:1px solid #444; border-radius:5px; font-size:14px; margin:10px 0;'>"));
    server.sendContent(F("<div style='margin-top:15px; display:flex; gap:10px;'>"));
    server.sendContent(F("<button onclick='setTime()' class='nav-btn btn-active' style='flex:1;'>SET</button>"));
    server.sendContent(F("<button onclick='hideTimeDialog()' class='nav-btn' style='flex:1; background:#666;'>CANCEL</button>"));
    server.sendContent(F("</div><div id='timeStatus' style='margin-top:10px; font-size:0.8em; color:#4caf50; text-align:center;'></div></div>"));

    server.sendContent(F("<div class='rdrwrap' id='rdrWrap'><div class='radar' id='rdr' style='margin:0;flex-shrink:0;'>"));
    server.sendContent(F("<div class='r-circle' style='width:90px;height:90px;'></div>"));
    server.sendContent(F("<div class='r-circle' style='width:45px;height:45px;'></div>"));
    server.sendContent(F("<div class='r-cross-v'></div><div class='r-cross-h'></div><div class='sweep'></div></div>"));
    server.sendContent(F("<div class='dev-counts'><div>WiFi: <b id='wifiCount'>0</b></div><div>BLE: <b id='bleCount'>0</b></div></div></div>"));
    server.sendContent(F("<form id='devForm' action='/add_multi_white' method='POST' onsubmit=\"event.preventDefault();submitTo(this.action);return false;\">"));
    server.sendContent(F("<div id='container'></div><div class='nav' id='actionBar' style='margin-top:10px;'></div></form>"));
    if (!server.client().connected()) return;

    // Tiny scratch String for a few dynamic JS literals only (never accumulate HTML).
    String html;

    // Chunk 4: JS from flash — sendContent(F()) each piece (no big heap String)
    server.sendContent(F("<script>let up=true; let kM=[];"));
    server.sendContent(F("function shoot(){ let r=document.getElementById('rdr'); if(!r)return; let b=document.createElement('div'); b.className='blip'; b.style.left=(Math.random()*70+15)+'%'; b.style.top=(Math.random()*70+15)+'%'; r.appendChild(b); setTimeout(()=>b.remove(),6000); }"));
    server.sendContent(F("async function submitTo(u){ var boxes=document.querySelectorAll('#devForm input[name=ids]:checked'); if(!boxes.length){alert('Select a device first (tick a box)');return;} var ids=[]; for(var i=0;i<boxes.length;i++){ ids.push(boxes[i].value); var card=boxes[i].closest('.card'); if(card)card.remove(); } lastContainerHTML=''; for(var j=0;j<ids.length;j++){ var url=u+(u.indexOf('?')>=0?'&':'?')+'ids='+encodeURIComponent(ids[j]); try{ await fetch(url,{method:'GET',cache:'no-store'}); }catch(e){} } setTimeout(function(){update(true);},200); }"));
    server.sendContent(F("async function toggleFilter(){ let btn=document.getElementById('filterBtn'); if(!btn||btn.disabled)return; btn.disabled=true; try{ let res=await fetch('/toggle_filter'); let data=await res.json(); let isFilter=data.filter; btn.className=isFilter?'nav-btn btn-active':'nav-btn'; btn.innerText=isFilter?'FILTER':'ALL'; up=true; setTimeout(()=>update(),100); }catch(e){} setTimeout(()=>btn.disabled=false,300); }"));
    // SPA always includes main chrome JS
    {
        if (!server.client().connected()) return;
        server.sendContent(F("function showTimeDialog(){ let d=document.getElementById('timeDialog'); let o=document.getElementById('timeDialogOverlay'); if(!d||!o)return; let now=new Date(); let year=now.getFullYear(); let month=String(now.getMonth()+1).padStart(2,'0'); let day=String(now.getDate()).padStart(2,'0'); let hours=String(now.getHours()).padStart(2,'0'); let minutes=String(now.getMinutes()).padStart(2,'0'); let datetimeString=year+'-'+month+'-'+day+'T'+hours+':'+minutes; document.getElementById('datetimeInput').value=datetimeString; o.style.display='block'; d.style.display='block'; }"));
        server.sendContent(F("function hideTimeDialog(){ let d=document.getElementById('timeDialog'); let o=document.getElementById('timeDialogOverlay'); if(d)d.style.display='none'; if(o)o.style.display='none'; let s=document.getElementById('timeStatus'); if(s)s.innerText=''; }"));
        if (!server.client().connected()) return;
        server.sendContent(F("async function setTime(){ let input=document.getElementById('datetimeInput'); if(!input||!input.value){ document.getElementById('timeStatus').innerText='Please select date and time'; return; } let datetime=new Date(input.value+'Z'); if(isNaN(datetime.getTime())){ document.getElementById('timeStatus').innerText='Invalid date/time'; return; } let timestamp=Math.floor(datetime.getTime()/1000); document.getElementById('timeStatus').innerText='Getting location...'; try{ let position=await new Promise((resolve,reject)=>{ if(!navigator.geolocation){ reject(new Error('Geolocation not supported')); return; } navigator.geolocation.getCurrentPosition(resolve,reject,{timeout:5000,maximumAge:60000,enableHighAccuracy:true}); }); let lat=position.coords.latitude; let lon=position.coords.longitude; document.getElementById('timeStatus').innerText='Setting time and location...'; let res=await fetch('/set_time?timestamp='+timestamp+'&lat='+lat+'&lon='+lon); let data=await res.json(); if(data.success){ document.getElementById('timeStatus').innerText='Time and location set successfully!'; setTimeout(()=>hideTimeDialog(),2000); }else{ document.getElementById('timeStatus').innerText='Failed: '+data.error; } }catch(e){ if(e.message&&e.message.includes('Geolocation')){ document.getElementById('timeStatus').innerText='Location not available, setting time only...'; try{ let res=await fetch('/set_time?timestamp='+timestamp); let data=await res.json(); if(data.success){ document.getElementById('timeStatus').innerText='Time set (no location)'; setTimeout(()=>hideTimeDialog(),2000); }else{ document.getElementById('timeStatus').innerText='Failed: '+data.error; } }catch(e2){ document.getElementById('timeStatus').innerText='Error: '+e2.message; } }else{ document.getElementById('timeStatus').innerText='Error: '+e.message; } } }"));
        server.sendContent(F("async function setWindow3(){ let sel=document.getElementById('window3Select'); if(!sel||gpsLocked)return; let val=sel.value; try{ let res=await fetch('/set_window3?ms='+val); let data=await res.json(); if(data.success){ console.log('Window3 set to '+val+'ms'); }else{ console.log('Failed to set window3'); sel.value=window3Value; } }catch(e){ console.log('Error setting window3: '+e.message); sel.value=window3Value; } }"));
        if (!server.client().connected()) return;
        server.sendContent(F("async function autoSetTime(){ let now=new Date(); let timestamp=Math.floor(now.getTime()/1000); try{ let position=await new Promise((resolve,reject)=>{ if(!navigator.geolocation){ reject(new Error('Geolocation not supported')); return; } navigator.geolocation.getCurrentPosition(resolve,reject,{timeout:5000,maximumAge:60000,enableHighAccuracy:true}); }); let res=await fetch('/set_time?timestamp='+timestamp+'&lat='+position.coords.latitude+'&lon='+position.coords.longitude); let data=await res.json(); if(!data.success) showTimeDialog(); }catch(e){ try{ let res=await fetch('/set_time?timestamp='+timestamp); let data=await res.json(); if(!data.success) showTimeDialog(); }catch(e2){ showTimeDialog(); } } }"));
        html = "";
        html += F("let gpsLocked=");
        html += gpsSourceLocked ? F("true") : F("false");
        html += F("; let gpsSource=");
        html += String((int)gpsSource);
        html += F("; let window3Value='");
        html += String(TIME_WINDOW_3_MS);
        html += F("';");
        server.sendContent(html);
        html = "";
        server.sendContent(F("async function setGpsSource(){ let sel=document.getElementById('gpsSourceSelect'); if(!sel||gpsLocked)return; let val=sel.value; try{ let res=await fetch('/set_gps_source?source='+val); let data=await res.json(); if(data.success){ gpsSource=parseInt(val); }else{ sel.value=gpsSource; } }catch(e){ sel.value=gpsSource; } }"));
        server.sendContent(F("async function toggleGpsLock(){ gpsLocked=!gpsLocked; let gpsSelect=document.getElementById('gpsSourceSelect'); let window3Select=document.getElementById('window3Select'); let icon=document.getElementById('gpsLockIcon'); if(!gpsSelect||!window3Select||!icon)return; if(gpsLocked){ gpsSelect.disabled=true; window3Select.disabled=true; icon.innerText='🔒'; }else{ gpsSelect.disabled=false; window3Select.disabled=false; icon.innerText='🔓'; } try{ await fetch('/set_gps_lock?locked='+(gpsLocked?1:0)); }catch(e){} }"));
        if (!server.client().connected()) return;
        server.sendContent(F("let gpsRetryCount=0; const MAX_GPS_RETRIES=3; let gpsRequestInProgress=false; let gpsLocationSent=false;"));
        server.sendContent(F("async function updateLocationFromPhone(){ if(gpsRequestInProgress)return; if(gpsSource!==1&&gpsSource!==2){let debug=document.getElementById('gps-debug');if(debug){let satEl=document.getElementById('sat-count');let satTxt=satEl?satEl.innerText:'';if(satTxt==='RX/TX!'){debug.innerText='RX/TX swapped!';debug.style.color='#f44336';}else if(satTxt==='NoGPS'){debug.innerText='No GPS module';debug.style.color='#ff9800';}else if(satTxt==='Init'){debug.innerText='GPS init...';debug.style.color='#2196f3';}else if(satTxt==='Auto'){debug.innerText='Auto-baud...';debug.style.color='#2196f3';}else{debug.innerText='Device GPS';debug.style.color='#4caf50';}}return;} let debug=document.getElementById('gps-debug'); function setDebug(msg,color){ if(debug){ debug.innerText=msg; debug.style.color=color||'#666'; } } if(!navigator.geolocation){ setDebug('Not supported','#ff9800'); return; } gpsRequestInProgress=true; try{ if(!gpsLocationSent){setDebug('Requesting...','#666');} let position=await new Promise((resolve,reject)=>{ let timeoutId=setTimeout(()=>reject(new Error('Timeout')),15000); navigator.geolocation.getCurrentPosition((pos)=>{ clearTimeout(timeoutId); resolve(pos); },(err)=>{ clearTimeout(timeoutId); reject(err); },{timeout:15000,maximumAge:3600000,enableHighAccuracy:false}); }); let res=await fetch('/update_location?lat='+position.coords.latitude+'&lon='+position.coords.longitude); if(!res.ok) throw new Error('Server error'); let data=await res.json(); if(data.success){ gpsLocationSent=true; gpsRetryCount=0; setDebug('OK','#4caf50'); }else{ setDebug('Error','#ff9800'); } gpsRequestInProgress=false; }catch(e){ let msg=e.message||String(e); gpsRequestInProgress=false; if(msg.includes('secure')||msg.includes('HTTPS')||msg.includes('insecure')){ setDebug('HTTP blocked - Try Firefox','#ff9800'); }else if(msg.includes('Timeout')||msg.includes('timeout')||e.code===3){ gpsRetryCount++; if(gpsRetryCount<MAX_GPS_RETRIES){ setDebug('Retry '+gpsRetryCount+'/'+MAX_GPS_RETRIES,'#ff9800'); setTimeout(()=>updateLocationFromPhone(),10000); }else{ setDebug('No signal - open Maps first','#ff9800'); gpsRetryCount=0; setTimeout(()=>updateLocationFromPhone(),60000); } }else if(msg.includes('denied')||msg.includes('Permission')||e.code===1){ setDebug('Permission denied','#ff9800'); }else{ setDebug('Error','#ff9800'); } } }"));
        server.sendContent(F("setInterval(updateLocationFromPhone,15000);"));
        server.sendContent(F("setTimeout(function(){ if(gpsSource===1||gpsSource===2){ updateLocationFromPhone().catch(function(){}); } },1000);"));
        server.sendContent(F("function applyBat(j){var el=document.getElementById('bat-icon');if(!el||!j)return;var b=parseInt(j.bat,10);if(isNaN(b)||b<0){el.innerText='--%';el.className='bat-text';}else{el.innerText=b+'%';el.className='bat-text '+(b<=15?'bat-low':(b<=40?'bat-mid':'bat-ok'));}}"));
        server.sendContent(F("function loadIpDiag(){fetch('/ip').then(function(r){return r.json();}).then(function(j){applyBat(j);}).catch(function(){});} setTimeout(loadIpDiag,2500); setInterval(loadIpDiag,30000);"));
    }
    html = "";
    if (!server.client().connected()) return;
    
    // Chunk 5: SPA pageType + update()
    html += "let pageType='";
    html += pageTypeInit;
    html += "'; ";
    html += "function pageTitleOf(t){return t==='white'?' - WHITELIST':t==='router'?' - ROUTERS':t==='ble'?' - BLUETOOTH':t==='randomized'?' - RANDOM':'';} ";
    server.sendContent(html); html = "";  // flush: keep String small (heap fragmented)
    server.sendContent(F("function updateActionBar(){ var bar=document.getElementById('actionBar'); var f=document.getElementById('devForm'); var fb=document.getElementById('filterBtn'); var chrome=document.getElementById('mainChrome'); var rdr=document.getElementById('rdrWrap'); var sub=document.getElementById('pageSub'); if(sub)sub.innerText=pageTitleOf(pageType); if(chrome)chrome.style.display=(pageType==='main')?'':'none'; if(rdr)rdr.style.display=(pageType==='main')?'':'none'; if(fb)fb.style.display=(pageType==='main')?'':'none'; if(!bar||!f)return; bar.innerHTML=''; function addBtn(label, act, bg){ var b=document.createElement('button'); b.type=(act==='submit')?'submit':'button'; b.className='nav-btn'+(bg&&bg.indexOf('active')>=0?' btn-active':''); b.innerText=label; if(bg&&bg.charAt(0)==='#'){ b.style.background=bg; b.style.border='none'; } if(act&&act.charAt(0)==='/'){ b.onclick=function(){ submitTo(act); }; } bar.appendChild(b); } if(pageType==='white'){ f.action='/rem_white'; addBtn('REMOVE SELECTED','submit','#b71c1c'); } else if(pageType==='router'){ f.action='/rem_router'; addBtn('+ WHITE','/add_multi_white','active'); addBtn('REMOVE','submit','#b71c1c'); } else { f.action='/add_multi_white'; addBtn('+ WHITE','/add_multi_white','active'); var b2=document.createElement('button'); b2.type='button'; b2.className='nav-btn'; b2.innerText='+ ROUTER'; b2.style.background='#6a1b9a'; b2.style.borderColor='#9c27b0'; b2.onclick=function(){ submitTo('/add_multi_router'); }; bar.appendChild(b2); } }"));
    server.sendContent(F("let lastContainerHTML=''; let updatePending=false; let navQueued=false; let updateCtrl=null; let isScrolling=false; let scrollTimeout=null;"));
    server.sendContent(F("window.addEventListener('scroll',function(){ isScrolling=true; if(scrollTimeout)clearTimeout(scrollTimeout); scrollTimeout=setTimeout(function(){ isScrolling=false; },150); },{passive:true});"));
    // Always clear updatePending on switch + schedule. Catch must retry navQueued (incl. AbortError).
    server.sendContent(F("function switchPage(t){ pageType=t||'main'; lastContainerHTML=''; updateActionBar(); var c=document.getElementById('container'); if(c)c.innerHTML='<p style=\"color:#888;text-align:center;margin-top:20px;\">Loading...</p>'; if(updateCtrl){try{updateCtrl.abort();}catch(e){}} updatePending=false; navQueued=true; setTimeout(function(){update(true);},50); try{history.replaceState(null,'','/');}catch(e){} }"));
    if (!server.client().connected()) return;
    server.sendContent(F("async function update(force){ if(updatePending){ if(force)navQueued=true; return; } updatePending=true; navQueued=false; var reqType=pageType; try{ updateCtrl=new AbortController(); var to=setTimeout(function(){try{updateCtrl.abort();}catch(e){}},8000); let res=await fetch('/get_data?type='+encodeURIComponent(reqType),{signal:updateCtrl.signal,cache:'no-store'}); clearTimeout(to); if(!res||!res.ok){updatePending=false; if(navQueued)setTimeout(function(){update(true);},50); return;} let txt=await res.text(); if(!txt||txt.length<5){updatePending=false; if(navQueued)setTimeout(function(){update(true);},50); return;} let raw=txt.split('|'); if(raw.length<8){updatePending=false; if(navQueued)setTimeout(function(){update(true);},50); return;} let p=raw.slice(0,8); p.push(raw.slice(8).join('|')); if(reqType!==pageType){updatePending=false; setTimeout(function(){update(true);},20); return;}"));
    server.sendContent(F("let sdEl=document.getElementById('sd-icon'); if(sdEl){ let sdVal=(p[0]||'').trim(); sdEl.className='sd-text '+((sdVal==='1')?'sd-ok':''); } let satEl=document.getElementById('sat-count'); if(satEl){ let satText=(p[1]||'0').trim(); satEl.innerText=satText; satEl.style.color=(satText==='RX/TX!')?'#f44336':(satText==='NoGPS'?'#ff9800':''); } let gpsEl=document.getElementById('gps-icon'); if(gpsEl){ let gpsVal=(p[2]||'').trim(); gpsEl.className='stat-icon '+((gpsVal==='1')?'icon-ok':'icon-invalid'); }"));
    server.sendContent(F("if(pageType==='main'&&p[4]&&p[4].length>0){ p[4].split(',').forEach(function(m){ if(m&&m.length>5&&!kM.includes(m)){ shoot(); kM.push(m); } }); } let wc=document.getElementById('wifiCount'); let bc=document.getElementById('bleCount'); if(wc&&p[6]!==undefined)wc.innerText=p[6]; if(bc&&p[7]!==undefined)bc.innerText=p[7]; if(pageType==='main'&&p[5]!==undefined){ let filterState=p[5]==='1'; let btn=document.getElementById('filterBtn'); if(btn){ btn.className=filterState?'nav-btn btn-active':'nav-btn'; btn.innerText=filterState?'FILTER':'ALL'; } } let container=document.getElementById('container'); if(container){ let newHTML=p[8]||''; if(newHTML!==lastContainerHTML){ container.innerHTML=newHTML; lastContainerHTML=newHTML; } } updatePending=false; if(navQueued)setTimeout(function(){update(true);},20); }catch(e){ updatePending=false; if(navQueued)setTimeout(function(){update(true);},50); } }"));
    // Delay first /get_data — immediate update() after huge HTML was SoftAP death (page flash then drop).
    html = "if(window.updateInterval){clearInterval(window.updateInterval);} window.updateInterval=setInterval(update,";
    html += String(DATA_UPDATE_INTERVAL);
    html += "); updateActionBar(); setTimeout(function(){update();},1800);</script></body></html>";
    if (server.client().connected()) {
        server.sendContent(html);
        server.sendContent("");
        server.client().flush();
        server.client().stop();
    }
    html = "";
    html = "";
    bumpHttpPriority();
    Serial.print("[HTTP] / done heap=");
    Serial.print(ESP.getFreeHeap());
    Serial.print(" minFree=");
    Serial.println(ESP.getMinFreeHeap());
}

void handleAddWhite() {
    bumpHttpPriority();
    int added = 0;
    for (int i = 0; i < server.args() && added < 4; i++) {
        if (server.argName(i) != "ids") continue;
        String id = server.arg(i);
        id.toUpperCase();
        if (id.length() < 11) continue;
        whitelist.insert(id);
        knownRouters.erase(id);
        auto wit = potentialFollowers.find(id);
        if (wit != potentialFollowers.end()) {
            String n = wit->second.name;
            n.trim();
            if (n.length() > 0 && n != "Unknown" && n != "Unnamed") {
                whitelistSavedName[id] = n;
                whitelistNameHide.insert(n);
            }
            String t = wit->second.type;
            if (t == "BLE" || t == "WiFi") whitelistSavedType[id] = t;
        }
        added++;
    }
    if (added > 0) {
        needsSaveWhitelist = true;
        needsSaveWhitelistNvs = true;
        Serial.print("[HTTP] +WHITE ");
        Serial.println(added);
    }
    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(200, "text/plain", String(added));
    server.client().stop();
    lastHttpResponseTime = millis();
}

void handleAddRouter() {
    Serial.print("[HTTP] /add_multi_router args=");
    Serial.println(server.args());
    int added = 0;
    for (int i = 0; i < server.args(); i++) {
        if (server.argName(i) == "ids") {
            String idM = server.arg(i);
            idM.toUpperCase();
            if (idM.length() < 11) continue;
            knownRouters.insert(idM);
            if (potentialFollowers.count(idM)) {
                potentialFollowers[idM].isRouter = true;
                potentialFollowers[idM].type = "WiFi";
            }
            added++;
        }
    }
    if (added > 0) needsSaveRouters = true;
    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(200, "text/plain", String(added));
    server.client().stop();
    lastHttpResponseTime = millis();
}

void handleRemWhite() {
    for (int i = 0; i < server.args(); i++) {
        if (server.argName(i) == "ids") {
            String id = server.arg(i);
            id.toUpperCase();
            whitelist.erase(id);
            whitelistSavedName.erase(id);
            whitelistSavedType.erase(id);
        }
    }
    rebuildWhitelistNameHide();
    needsSaveWhitelist = true;
    needsReloadFindings = true;
    needsSaveWhitelistNvs = true;
    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(200, "text/plain", "ok");
    server.client().stop();
    lastHttpResponseTime = millis();
}

void handleRemRouter() {
    for (int i = 0; i < server.args(); i++) {
        if (server.argName(i) == "ids") {
            String idM = server.arg(i);
            idM.toUpperCase();
            knownRouters.erase(idM);
            if (potentialFollowers.count(idM)) {
                potentialFollowers[idM].isRouter = false;
            }
        }
    }
    needsSaveRouters = true;
    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(200, "text/plain", "ok");
    server.client().stop();
    lastHttpResponseTime = millis();
}

void handleToggleFilter() {
    bumpHttpPriority();
    filterEnabled = !filterEnabled;
    needsSaveFilterNvs = true;  // NVS in HTTP stalls SoftAP
    
    String jsonResponse = "{\"filter\":";
    jsonResponse += String(filterEnabled ? "true" : "false");
    jsonResponse += "}";
    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(200, "application/json", jsonResponse);
    lastHttpResponseTime = millis();
    server.client().stop();
}

// V2.4.5: Handle TIME_WINDOW_3_MS setting
void handleSetWindow3() {
    Serial.println("[HTTP] GET /set_window3");
    
    if (server.hasArg("ms")) {
        unsigned long newValue = server.arg("ms").toInt();
        
        // Validate value (must be one of the allowed values)
        if (newValue == TIME_WINDOW_3_DEFAULT || newValue == TIME_WINDOW_3_1H || 
            newValue == TIME_WINDOW_3_2H || newValue == TIME_WINDOW_3_4H || 
            newValue == TIME_WINDOW_3_8H || newValue == TIME_WINDOW_3_12H || 
            newValue == TIME_WINDOW_3_24H) {
            
            TIME_WINDOW_3_MS = newValue;
            saveWindow3Config();  // Save to SD card
            
            // CRITICAL: Immediately update time windows and recalculate scores with new window
            updateTimeWindows();
            updateAllPersistenceScores();
            
            Serial.print("[CONFIG] TIME_WINDOW_3_MS set to: ");
            Serial.print(TIME_WINDOW_3_MS / 60000);
            Serial.println(" minutes");
            Serial.println("[CONFIG] Time windows and persistence scores updated immediately");
            
            server.sendHeader("Connection", "close");
            server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
            server.send(200, "application/json", "{\"success\":true}");
            server.client().stop();
        } else {
            Serial.println("[CONFIG] Invalid TIME_WINDOW_3_MS value");
            server.sendHeader("Connection", "close");
            server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
            server.send(400, "application/json", "{\"success\":false,\"error\":\"Invalid value\"}");
            server.client().stop();
        }
    } else {
        server.sendHeader("Connection", "close");
        server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
        server.send(400, "application/json", "{\"success\":false,\"error\":\"Missing ms parameter\"}");
        server.client().stop();
    }
}

void handleSafeShutdown() {
    Serial.println("[HTTP] POST /safe_shutdown");
    safeShutdownRequested = true;
    Serial.println("[SHUTDOWN] Safe shutdown requested - stopping new SD writes");
    
    // Wait for any ongoing SD operations to complete (with timeout)
    unsigned long startWait = millis();
    const unsigned long MAX_WAIT_MS = 5000;  // Max 5 seconds wait
    
    while (sdBusy && (millis() - startWait < MAX_WAIT_MS)) {
        delay(100);
        yield();
    }
    
    // Check if SD is now idle
    if (!sdBusy) {
        safeShutdownReady = true;
        Serial.println("[SHUTDOWN] Safe to power off - all SD operations complete");
        setRgbLed(0, 255, 0);  // Green LED = safe to power off
    } else {
        Serial.println("[SHUTDOWN] WARNING: SD operations still in progress after timeout");
    }
    
    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(200, "application/json", "{\"success\":true,\"ready\":" + String(safeShutdownReady ? "true" : "false") + "}");
}

void handleSetTime() {
    Serial.println("[HTTP] POST /set_time");
    
    if (server.hasArg("timestamp")) {
        unsigned long timestamp = server.arg("timestamp").toInt();
        
            // Phone lat/lon ONLY for Phone/Both — SoftAP geo must not overwrite Device GPS.
            bool locationSet = false;
            if (server.hasArg("lat") && server.hasArg("lon") &&
                (gpsSource == GPS_SOURCE_PHONE || gpsSource == GPS_SOURCE_BOTH)) {
                double lat = server.arg("lat").toDouble();
                double lon = server.arg("lon").toDouble();
                if (gpsCoordsInRange(lat, lon) && gpsJumpOk(lat, lon)) {
                    gpsCommitFix(lat, lon);
                    lastPhoneLocationUpdate = millis();
                    locationSet = true;
                }
            }
        
        (void)timestamp;
        Serial.println("[TIME] Phone clock ignored — time comes from GPS satellites");
        String jsonResponse = "{\"success\":true,\"source\":\"gps\"";
        if (locationSet) jsonResponse += ",\"location\":true";
        jsonResponse += "}";
        server.sendHeader("Connection", "close");
        server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
        server.send(200, "application/json", jsonResponse);
        server.client().stop();
    } else {
        server.sendHeader("Connection", "close");
        server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
        server.send(400, "application/json", "{\"success\":false,\"error\":\"No timestamp provided\"}");
        server.client().stop();
    }
}

// Return ESP32 IP address as JSON
void handleGetIp() {
    bumpHttpPriority();
    Serial.println("[HTTP] GET /ip");
    IPAddress ip = WiFi.softAPIP();
    String json = "{\"ip\":\"";
    json += String(ip[0]) + "." + String(ip[1]) + "." + String(ip[2]) + "." + String(ip[3]);
    json += "\",\"status\":\"ap\",\"ssid\":\"";
    json += AFOSCA_AP_SSID;
    json += "\",\"clients\":";
    json += String(WiFi.softAPgetStationNum());
    json += ",\"boot\":\"";
    json += bootResetReason;
    json += "\",\"prev\":\"";
    json += prevResetReason;
    json += "\",\"prevAliveS\":";
    json += String(prevAliveSec);
    json += ",\"aliveS\":";
    json += String(millis() / 1000UL);
    json += ",\"bat\":";
    json += String(batPercent);
    json += ",\"batV\":";
    json += String(batVolts, 2);
    json += "}";
    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(200, "application/json", json);
    lastHttpResponseTime = millis();
    server.client().stop();
}

void handleUpdateLocation() {
    Serial.println("[HTTP] GET /update_location - RECEIVED!");
    Serial.print("GPS source: ");
    Serial.println((int)gpsSource);
    
    if (server.hasArg("lat") && server.hasArg("lon")) {
        double lat = server.arg("lat").toDouble();
        double lon = server.arg("lon").toDouble();
        
        Serial.print("Received coordinates: ");
        Serial.print(lat, 6);
        Serial.print(", ");
        Serial.println(lon, 6);
        
        if (gpsSource != GPS_SOURCE_PHONE && gpsSource != GPS_SOURCE_BOTH) {
            server.sendHeader("Connection", "close");
            server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
            server.send(200, "application/json", "{\"success\":true,\"ignored\":true}");
            server.client().stop();
        } else if (gpsCoordsInRange(lat, lon) && gpsJumpOk(lat, lon)) {
            gpsCommitFix(lat, lon);
            lastPhoneLocationUpdate = millis();
            server.sendHeader("Connection", "close");
            server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
            server.send(200, "application/json", "{\"success\":true}");
            server.client().stop();
        } else {
            server.sendHeader("Connection", "close");
            server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
            server.send(400, "application/json", "{\"success\":false,\"error\":\"Invalid coordinates\"}");
            server.client().stop();
        }
    } else {
        Serial.println("Missing lat/lon parameters");
        server.sendHeader("Connection", "close");
        server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
        server.send(400, "application/json", "{\"success\":false,\"error\":\"Missing lat/lon parameters\"}");
        server.client().stop();
    }
}

// V2.MAP1: Set GPS source (Device/Phone/Both)
void handleSetGpsSource() {
    Serial.println("[HTTP] POST /set_gps_source");
    
    if (gpsSourceLocked) {
        server.sendHeader("Connection", "close");
        server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
        server.send(403, "application/json", "{\"success\":false,\"error\":\"GPS source is locked\"}");
        server.client().stop();
        return;
    }
    
    if (server.hasArg("source")) {
        int sourceValue = server.arg("source").toInt();
        if (sourceValue >= 0 && sourceValue <= 2) {
            gpsSource = (GpsSource)sourceValue;
            saveGpsSourceConfig();
            Serial.print("GPS source set to: ");
            if (gpsSource == GPS_SOURCE_DEVICE) Serial.println("Device GPS");
            else if (gpsSource == GPS_SOURCE_PHONE) Serial.println("Phone GPS");
            else Serial.println("Both");
            server.sendHeader("Connection", "close");
            server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
            server.send(200, "application/json", "{\"success\":true,\"source\":" + String(sourceValue) + "}");
            server.client().stop();
        } else {
            server.sendHeader("Connection", "close");
            server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
            server.send(400, "application/json", "{\"success\":false,\"error\":\"Invalid source value\"}");
            server.client().stop();
        }
    } else {
        server.sendHeader("Connection", "close");
        server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
        server.send(400, "application/json", "{\"success\":false,\"error\":\"Missing source parameter\"}");
        server.client().stop();
    }
}

// V2.MAP1: Toggle GPS source lock
void handleSetGpsLock() {
    Serial.println("[HTTP] POST /set_gps_lock");
    
    if (server.hasArg("locked")) {
        gpsSourceLocked = (server.arg("locked").toInt() == 1);
        saveGpsLockConfig();
        Serial.print("GPS lock set to: ");
        Serial.println(gpsSourceLocked ? "Locked" : "Unlocked");
        server.sendHeader("Connection", "close");
        server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
        server.send(200, "application/json", "{\"success\":true,\"locked\":" + String(gpsSourceLocked ? "true" : "false") + "}");
        server.client().stop();
    } else {
        server.sendHeader("Connection", "close");
        server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
        server.send(400, "application/json", "{\"success\":false,\"error\":\"Missing locked parameter\"}");
        server.client().stop();
    }
}

// ============================================================================
// V2.4.5: PERSISTENCE SCORE SYSTEM
// ============================================================================

// Update RSSI variance tracking for a device
void updateRssiVariance(TrackingInfo& info, int rssi) {
    // Cap samples to prevent int/long overflow / score drift on long-lived devices
    if (info.rssiSampleCount >= 500) {
        info.rssiSum = (int)((long)info.rssiSum * 4 / 5) + rssi;
        info.rssiSumSq = (info.rssiSumSq * 4 / 5) + (long)rssi * rssi;
        info.rssiSampleCount = (info.rssiSampleCount * 4 / 5) + 1;
    } else {
        info.rssiSum += rssi;
        info.rssiSumSq += (long)rssi * rssi;
        info.rssiSampleCount++;
    }
    if (info.appearanceCount < 100000) info.appearanceCount++;
    
    if (!info.timeWindow1) {
        info.windowUpdateTime = millis();
    }
    info.timeWindow1 = true;
}

// Calculate RSSI variance (lower = more stable = more suspicious)
float getRssiVariance(const TrackingInfo& info) {
    if (info.rssiSampleCount < 2) return 100.0;  // High variance if not enough samples
    
    float mean = (float)info.rssiSum / info.rssiSampleCount;
    float variance = ((float)info.rssiSumSq / info.rssiSampleCount) - (mean * mean);
    return variance > 0 ? variance : 0;
}

// Update time windows for all devices (call every 30 seconds)
// V2.4.5 FINAL: Windows accumulate during continuous detection, then age through windows when silent
void updateTimeWindows() {
    unsigned long now = millis();
    
    for (auto& pair : potentialFollowers) {
        TrackingInfo& info = pair.second;
        unsigned long timeSinceLastSeen = safeTimeDiff(now, info.lastSeen);
        unsigned long timeSinceWindowEntry = safeTimeDiff(now, info.windowUpdateTime);
        
        // More than 30 minutes since last seen - clear everything
        if (timeSinceLastSeen >= TIME_WINDOW_3_MS) {
            if (info.timeWindow1 || info.timeWindow2 || info.timeWindow3) {
                info.timeWindow1 = false;
                info.timeWindow2 = false;
                info.timeWindow3 = false;
                info.appearanceCount = 0;
                info.rssiSum = 0;
                info.rssiSumSq = 0;
                info.rssiSampleCount = 0;
            }
            continue;
        }
        
        // Save previous states BEFORE any modifications
        bool wasInWindow1 = info.timeWindow1;
        bool wasInWindow2 = info.timeWindow2;
        
        // ACCUMULATION (continuous detection): If device stays in window1 for extended time,
        // it also gets marked as present in older windows (sustained presence)
        if (wasInWindow1 && timeSinceWindowEntry >= TIME_WINDOW_1_MS) {
            info.timeWindow2 = true;
        }
        if (wasInWindow1 && timeSinceWindowEntry >= TIME_WINDOW_2_MS) {
            info.timeWindow3 = true;
        }
        
        // AGING (device stopped being detected): When window expires, 
        // device ages into the next older window
        if (timeSinceLastSeen >= TIME_WINDOW_1_MS) {
            // Device leaving window1 range (not seen in last 10 min)
            if (wasInWindow1) {
                // Device WAS in window1, now ages into window2
                info.timeWindow2 = true;
            }
            info.timeWindow1 = false;
        }
        
        if (timeSinceLastSeen >= TIME_WINDOW_2_MS) {
            // Device leaving window2 range (not seen in last 20 min)
            if (wasInWindow2) {
                // Device WAS in window2, now ages into window3
                info.timeWindow3 = true;
            }
            info.timeWindow2 = false;
        }
        
        // Note: window3 expires when timeSinceLastSeen >= TIME_WINDOW_3_MS (handled above)
    }
}

// V2.4.5: Estimate distance from BLE RSSI (meters)
// Based on typical indoor environment with reference power -62 dBm at 1 meter
float estimateBleDistance(int rssi) {
    if (rssi >= -30) return 0.05f;  // 0-10 cm (immediate)
    if (rssi >= -40) return 0.15f;   // 10-20 cm (very strong)
    if (rssi >= -50) return 0.375f;  // 25-50 cm (strong)
    if (rssi >= -62) return 1.0f;    // ~1 meter (good)
    if (rssi >= -70) return 2.5f;    // 2-3 meters (stable)
    if (rssi >= -80) return 7.5f;    // 5-10 meters (weak)
    if (rssi >= -90) return 20.0f;   // 15-25 meters (very weak)
    return 30.0f;  // Beyond range
}

// V2.4.5: Estimate distance from WiFi RSSI (meters)
// Based on typical indoor environment
// Detects 5 GHz from channel (36+ = 5 GHz) OR name containing "5G" / "5GHz" / "5Ghz"
// 5 GHz attenuates ~10 dB more than 2.4 GHz, so same RSSI = shorter distance
// NOTE: Correction is applied ONLY ONCE, even if both channel and name indicate 5 GHz
float estimateWifiDistance(int rssi, int channel, const String& name) {
    // Detect 5 GHz: channel 36+ OR name contains "5G" / "5GHz" / "5Ghz"
    // Check channel first, then name (not both at the same time)
    bool is5GHz = false;
    
    if (channel >= 36) {
        // Channel 36+ = 5 GHz (most accurate method)
        is5GHz = true;
    } else if (name.length() > 0) {
        // Check name only if channel was not 5 GHz
        String nameLower = name;
        nameLower.toLowerCase();
        // Check for "5g", "5ghz" or "5ghz" (case-insensitive)
        if (nameLower.indexOf("5g") != -1) {
            is5GHz = true;
        }
    }
    
    // If 5 GHz, adjust RSSI by +10 dB (5 GHz attenuates 10 dB more, same RSSI = shorter distance)
    // NOTE: Correction is applied ONLY ONCE, even if both channel and name indicate 5 GHz
    int adjustedRssi = rssi;
    if (is5GHz) {
        adjustedRssi = rssi + 10;  // Compensate for 5 GHz attenuation (only once!)
    }
    
    // Use adjusted RSSI for distance calculation (2.4 GHz table)
    if (adjustedRssi >= -30) return 0.5f;   // < 0.5 meters (maximum power)
    if (adjustedRssi >= -42) return 2.0f;   // 1-3 meters (excellent)
    if (adjustedRssi >= -60) return 7.5f;   // 5-10 meters (good and reliable)
    if (adjustedRssi >= -70) return 15.0f;  // 10-20 meters (satisfactory)
    if (adjustedRssi >= -80) return 25.0f;  // > 20 meters (weak)
    return 50.0f;  // Beyond range
}

// V2.4.5: Format distance for display
String formatDistance(float meters) {
    if (meters < 1.0f) {
        return String((int)(meters * 100)) + " cm";
    } else if (meters < 1000.0f) {
        return String(meters, 1) + " m";
    } else {
        return String(meters / 1000.0f, 1) + " km";
    }
}

void handleSdReportFile() {
    if (!sdReady || sdBusy || !SD.exists("/AFOSCA_report.html")) {
        server.send(404, "text/plain", "No report yet — wait for SD save");
        return;
    }
    File f = SD.open("/AFOSCA_report.html", FILE_READ);
    if (!f) {
        server.send(404, "text/plain", "No report");
        return;
    }
    server.streamFile(f, "text/html");
    f.close();
}

void handleSdMapsFile() {
    if (!sdReady || sdBusy || !SD.exists("/AFOSCA_maps.txt")) {
        server.send(404, "text/plain", "No maps file yet");
        return;
    }
    File f = SD.open("/AFOSCA_maps.txt", FILE_READ);
    if (!f) {
        server.send(404, "text/plain", "No maps file");
        return;
    }
    server.streamFile(f, "text/plain");
    f.close();
}

void handleSdKmlFile() {
    if (!sdReady || sdBusy || !SD.exists("/AFOSCA_track.kml")) {
        server.send(404, "text/plain", "No KML yet");
        return;
    }
    File f = SD.open("/AFOSCA_track.kml", FILE_READ);
    if (!f) {
        server.send(404, "text/plain", "No KML");
        return;
    }
    server.sendHeader("Content-Disposition", "attachment; filename=AFOSCA_track.kml");
    server.streamFile(f, "application/vnd.google-earth.kml+xml");
    f.close();
}

// V2.MAP5: Self-contained offline map - draws encounter coordinates on canvas
// No external resources needed, works without internet
void handleDeviceMap() {
    String id = server.arg("id");
    id.toUpperCase();
    
    if (id.length() == 0 || potentialFollowers.count(id) == 0) {
        server.send(404, "text/html", "<html><body style='background:#0d0d0d;color:#eee;font-family:sans-serif;text-align:center;padding:40px;'><h2>Device not found</h2><a href='/' style='color:#4caf50;'>Back</a></body></html>");
        return;
    }
    
    const TrackingInfo& info = potentialFollowers[id];
    
    std::vector<std::pair<double, double>> coords;
    if (info.encounterCoordinates.size() > 0) {
        coords = info.encounterCoordinates;
    } else if (info.encounterLat != 0.0 && info.encounterLon != 0.0) {
        coords.push_back({info.encounterLat, info.encounterLon});
    }
    if (info.lastLat != 0.0 && info.lastLon != 0.0) {
        if (coords.empty()) {
            coords.push_back({info.lastLat, info.lastLon});
        } else {
            double dist = TinyGPSPlus::distanceBetween(
                coords.back().first, coords.back().second, info.lastLat, info.lastLon);
            if (dist >= 10.0) {
                coords.push_back({info.lastLat, info.lastLon});
            }
        }
    }
    
    if (coords.empty()) {
        server.send(200, "text/html", "<html><body style='background:#0d0d0d;color:#eee;font-family:sans-serif;text-align:center;padding:40px;'><h2>No GPS data</h2><a href='/' style='color:#4caf50;'>Back</a></body></html>");
        return;
    }
    
    String name = (info.type == "BLE") ? resolveBleDisplayName(info, id)
                                       : (info.name.length() > 0 ? info.name : "Unnamed");
    
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.sendHeader("Connection", "close");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(200, "text/html", "");
    
    server.sendContent(F("<!DOCTYPE html><html><head><meta charset='UTF-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>Map</title>"
        "<style>body{margin:0;background:#0d0d0d;color:#eee;font-family:sans-serif;text-align:center;}"
        ".hdr{padding:10px;background:#111;border-bottom:1px solid #333;}"
        "canvas{border:1px solid #333;margin:10px auto;display:block;background:#001a00;border-radius:8px;}"
        ".info{font-size:0.85em;color:#aaa;margin:4px;}"
        ".back{display:inline-block;margin:10px;padding:8px 16px;background:#2e7d32;color:#fff;text-decoration:none;border-radius:6px;font-weight:bold;}"
        ".coord-list{text-align:left;max-width:350px;margin:10px auto;padding:10px;background:#1a1a1a;border-radius:8px;font-size:0.8em;}"
        ".coord-item{padding:3px 0;border-bottom:1px solid #222;}</style></head><body>"));
    
    server.sendContent("<div class='hdr'><b style='color:#4caf50;'>");
    server.sendContent(name);
    server.sendContent("</b><br><span style='font-size:0.7em;color:#888;'>");
    server.sendContent(id);
    server.sendContent("</span></div>");
    
    // Build coordinate data as JS array
    String jsCoords = "<script>var pts=[";
    for (size_t i = 0; i < coords.size(); i++) {
        if (i > 0) jsCoords += ",";
        jsCoords += "[";
        jsCoords += String(coords[i].first, 6);
        jsCoords += ",";
        jsCoords += String(coords[i].second, 6);
        jsCoords += "]";
    }
    jsCoords += "];";
    server.sendContent(jsCoords);
    jsCoords = "";
    
    // Canvas drawing script - self-contained
    server.sendContent(F(
        "function draw(){"
        "var c=document.getElementById('map'),ctx=c.getContext('2d');"
        "var W=c.width,H=c.height,pad=40;"
        "if(pts.length==0)return;"
        "var minLat=pts[0][0],maxLat=pts[0][0],minLon=pts[0][1],maxLon=pts[0][1];"
        "for(var i=1;i<pts.length;i++){if(pts[i][0]<minLat)minLat=pts[i][0];if(pts[i][0]>maxLat)maxLat=pts[i][0];"
        "if(pts[i][1]<minLon)minLon=pts[i][1];if(pts[i][1]>maxLon)maxLon=pts[i][1];}"
        "var dLat=maxLat-minLat,dLon=maxLon-minLon;"
        "if(dLat<0.0005)dLat=0.0005;if(dLon<0.0005)dLon=0.0005;"
        "var cLat=(minLat+maxLat)/2,cLon=(minLon+maxLon)/2;"
        "minLat=cLat-dLat*0.7;maxLat=cLat+dLat*0.7;minLon=cLon-dLon*0.7;maxLon=cLon+dLon*0.7;"
        "dLat=maxLat-minLat;dLon=maxLon-minLon;"
        "function toX(lon){return pad+(lon-minLon)/dLon*(W-2*pad);}"
        "function toY(lat){return H-pad-(lat-minLat)/dLat*(H-2*pad);}"
    ));
    
    server.sendContent(F(
        "ctx.fillStyle='#001a00';ctx.fillRect(0,0,W,H);"
        "ctx.strokeStyle='#0a3a0a';ctx.lineWidth=0.5;"
        "for(var g=0;g<5;g++){var gy=pad+g*(H-2*pad)/4;ctx.beginPath();ctx.moveTo(pad,gy);ctx.lineTo(W-pad,gy);ctx.stroke();"
        "var gx=pad+g*(W-2*pad)/4;ctx.beginPath();ctx.moveTo(gx,pad);ctx.lineTo(gx,H-pad);ctx.stroke();}"
        "ctx.font='11px sans-serif';ctx.fillStyle='#4caf50';"
        "ctx.textAlign='center';ctx.fillText('N',W/2,14);ctx.fillText('S',W/2,H-4);"
        "ctx.textAlign='left';ctx.fillText('W',4,H/2);ctx.textAlign='right';ctx.fillText('E',W-4,H/2);"
    ));
    
    server.sendContent(F(
        "if(pts.length>1){ctx.strokeStyle='#4caf5088';ctx.lineWidth=2;ctx.setLineDash([6,4]);"
        "ctx.beginPath();ctx.moveTo(toX(pts[0][1]),toY(pts[0][0]));"
        "for(var i=1;i<pts.length;i++){ctx.lineTo(toX(pts[i][1]),toY(pts[i][0]));}"
        "ctx.stroke();ctx.setLineDash([]);}"
        "for(var i=0;i<pts.length;i++){"
        "var x=toX(pts[i][1]),y=toY(pts[i][0]);"
        "var col=(i==0)?'#4caf50':(i==pts.length-1)?'#f44336':'#ff9800';"
        "ctx.beginPath();ctx.arc(x,y,7,0,Math.PI*2);ctx.fillStyle=col;ctx.fill();"
        "ctx.strokeStyle='#fff';ctx.lineWidth=1.5;ctx.stroke();"
        "ctx.fillStyle='#fff';ctx.font='bold 10px sans-serif';ctx.textAlign='center';ctx.textBaseline='middle';"
        "ctx.fillText(''+(i+1),x,y);}"
    ));
    
    // Scale bar calculation
    server.sendContent(F(
        "var R=6371000,latR=cLat*Math.PI/180;"
        "var totalD=0;for(var i=1;i<pts.length;i++){"
        "var dla=(pts[i][0]-pts[i-1][0])*Math.PI/180,dlo=(pts[i][1]-pts[i-1][1])*Math.PI/180;"
        "var a=Math.sin(dla/2)*Math.sin(dla/2)+Math.cos(pts[i-1][0]*Math.PI/180)*Math.cos(pts[i][0]*Math.PI/180)*Math.sin(dlo/2)*Math.sin(dlo/2);"
        "totalD+=R*2*Math.atan2(Math.sqrt(a),Math.sqrt(1-a));}"
        "var scaleM=dLat*111320;var barLen=100,barM=scaleM*barLen/(H-2*pad);"
        "var nice=[10,20,50,100,200,500,1000,2000,5000];var sM=nice[0];"
        "for(var i=0;i<nice.length;i++){if(nice[i]<=barM*1.5){sM=nice[i];}}"
        "var sLen=sM/scaleM*(H-2*pad);"
        "ctx.strokeStyle='#eee';ctx.lineWidth=2;ctx.beginPath();"
        "ctx.moveTo(W-pad-sLen,H-18);ctx.lineTo(W-pad,H-18);ctx.stroke();"
        "ctx.fillStyle='#eee';ctx.font='10px sans-serif';ctx.textAlign='center';"
        "ctx.fillText((sM>=1000?(sM/1000)+'km':sM+'m'),W-pad-sLen/2,H-8);"
        "ctx.textAlign='left';ctx.fillStyle='#aaa';ctx.font='11px sans-serif';"
        "ctx.fillText('Total: '+(totalD>=1000?(totalD/1000).toFixed(1)+'km':Math.round(totalD)+'m'),pad,H-6);"
        "ctx.fillStyle='#4caf50';ctx.fillText('● Start',pad,22);"
        "ctx.fillStyle='#f44336';ctx.fillText('● End',pad+60,22);"
        "if(pts.length>2){ctx.fillStyle='#ff9800';ctx.fillText('● Mid',pad+105,22);}"
        "}</script>"
    ));
    
    server.sendContent(F("<canvas id='map' width='350' height='350'></canvas>"
        "<script>draw();</script>"));
    
    // Coordinate list
    server.sendContent("<div class='coord-list'>");
    for (size_t i = 0; i < coords.size(); i++) {
        server.sendContent("<div class='coord-item'><span style='color:");
        server.sendContent(i == 0 ? "#4caf50" : (i == coords.size() - 1 ? "#f44336" : "#ff9800"));
        server.sendContent(";font-weight:bold;'>");
        server.sendContent(String(i + 1));
        server.sendContent(".</span> ");
        server.sendContent(String(coords[i].first, 6));
        server.sendContent(", ");
        server.sendContent(String(coords[i].second, 6));
        server.sendContent("</div>");
    }
    server.sendContent("</div>");
    
    // Calculate total distance for display
    double totalDist = 0;
    for (size_t i = 1; i < coords.size(); i++) {
        totalDist += TinyGPSPlus::distanceBetween(
            coords[i-1].first, coords[i-1].second, coords[i].first, coords[i].second);
    }
    server.sendContent("<div class='info'>");
    server.sendContent(String(coords.size()));
    server.sendContent(" encounters | ");
    if (totalDist >= 1000) {
        server.sendContent(String(totalDist / 1000.0, 1));
        server.sendContent(" km");
    } else {
        server.sendContent(String((int)totalDist));
        server.sendContent(" m");
    }
    server.sendContent(" total</div>");
    
    server.sendContent(F("<a class='back' href='/'>&#8592; Back</a>"));
    server.sendContent(F("</body></html>"));
}

// Calculate persistence score for a device (0.0 - 1.0)
float calculatePersistenceScore(const TrackingInfo& info) {
    // 1. Window score (0-1): How many time windows is device present in?
    int windowCount = (info.timeWindow1 ? 1 : 0) + 
                      (info.timeWindow2 ? 1 : 0) + 
                      (info.timeWindow3 ? 1 : 0);
    float windowScore = windowCount / 3.0;
    
    // 2. Encounter score (0-1): Normalize encounter count (cap at 7)
    int encounters = min(info.encounterCount, 7);
    float encounterScore = (encounters - 1) / 6.0;  // 1 encounter = 0, 7+ = 1.0
    
    // 3. RSSI stability score (0-1): Low variance = high score
    float variance = getRssiVariance(info);
    // Variance typically ranges 0-400 for RSSI (-100 to -30 dBm)
    // Low variance (< 50) = very stable = suspicious
    float rssiScore = 1.0 - min(variance / 200.0f, 1.0f);
    
    // 4. Frequency score (0-1): How often seen in last 20 minutes
    // Expect 0-40 appearances in 20 minutes (scan every 30 seconds)
    float freqScore = min((float)info.appearanceCount / 30.0f, 1.0f);
    
    // 5. V2.4.5: Distance proximity score (0-1): Closer = higher risk
    // Estimate distance based on device type (BLE or WiFi)
    float estimatedDistance = 50.0f;  // Default: far away
    if (info.type == "BLE") {
        estimatedDistance = estimateBleDistance(info.lastRSSI);
    } else if (info.type == "WiFi") {
        estimatedDistance = estimateWifiDistance(info.lastRSSI, info.wifiChannel, info.name);
    }
    
    // Distance score: closer = higher score
    // Normalize: 0m = 1.0, 5m = 0.5, 10m = 0.25, 20m+ = 0.0
    // Use exponential decay for more realistic scoring
    float distanceScore = 0.0f;
    if (estimatedDistance < 20.0f) {
        // Exponential decay: score = e^(-distance/5)
        distanceScore = expf(-estimatedDistance / 5.0f);
    }
    
    // Weighted combination
    float score = (windowScore * WEIGHT_WINDOWS) +
                  (encounterScore * WEIGHT_ENCOUNTERS) +
                  (rssiScore * WEIGHT_RSSI_STABILITY) +
                  (freqScore * WEIGHT_FREQUENCY) +
                  (distanceScore * WEIGHT_DISTANCE);
    
    return min(max(score, 0.0f), 1.0f);  // Clamp to 0-1
}

// Get persistence level (1-7) from score
int getPersistenceLevel(float score) {
    if (score >= 0.90) return 7;  // FOLLOWER
    if (score >= 0.75) return 6;  // Severe
    if (score >= 0.60) return 5;  // Warning
    if (score >= 0.45) return 4;  // Suspicious
    if (score >= 0.30) return 3;  // Notable
    if (score >= 0.15) return 2;  // Recurring
    return 1;  // Normal
}

// Update persistence scores for all devices
void updateAllPersistenceScores() {
    for (auto& pair : potentialFollowers) {
        TrackingInfo& info = pair.second;
        info.persistenceScore = calculatePersistenceScore(info);
    }
}

// Get color for persistence level (returns CSS color string)
String getPersistenceColor(int level) {
    switch(level) {
        case 1: return "#4CAF50";  // Green
        case 2: return "#8BC34A";  // Light green
        case 3: return "#FFC107";  // Yellow/Amber
        case 4: return "#FF9800";  // Orange
        case 5: return "#f44336";  // Red
        case 6: return "#b71c1c";  // Dark red
        case 7: return "#000000";  // Black
        default: return "#9E9E9E"; // Gray
    }
}

// Get CSS class for blinking (levels 5-7)
String getBlinkClass(int level) {
    switch(level) {
        case 5: return "blink-slow";   // 1.5s
        case 6: return "blink-medium"; // 1.0s
        case 7: return "blink-fast";   // 0.5s
        default: return "";
    }
}

// ===================== Display (Waveshare ESP32-C6-Touch-LCD-1.47) =====================
// Same SPI object and transactions as the SD card, driven only from the loop. Never touches the radio.
#if AFOSCA_DISPLAY_ENABLE
static const uint16_t LCOL_BG     = 0x0862;   // dark blue-black background
static const uint16_t LCOL_CARD   = 0x2147;   // cards
static const uint16_t LCOL_SHADOW = 0x0000;
static const uint16_t LCOL_TEXT   = 0xFFFF;
static const uint16_t LCOL_DIM    = 0x8CB5;
static const uint16_t LCOL_HEAD   = 0x198B;   // top end of the top-bar gradient
static const uint16_t LCOL_GREEN  = 0x2E6B;
static const uint16_t LCOL_YELLOW = 0xF685;
static const uint16_t LCOL_ORANGE = 0xFCA0;
static const uint16_t LCOL_RED    = 0xD945;
static const uint16_t LCOL_CYAN   = 0x565F;
static const uint16_t LCOL_APPGR  = 0x4D6A;   // #4caf50 = the green of the app header
static const uint16_t LCOL_BLUE   = 0x2B79;

Arduino_DataBus* lcdBus = nullptr;
Arduino_GFX* lcd = nullptr;
bool displayReady = false;
unsigned long displayLastDraw = 0;
unsigned long displayBrightUntil = 0;
unsigned long displayAlertUntil = 0;
unsigned long displayTapOffUntil = 0;   // three taps turned it off: do not relight at once
uint8_t displayBlLevel = 0;
volatile bool displayBtnFlag = false;
volatile unsigned long displayBtnAt = 0;
int displayPage = 0;
uint8_t displayLastTop = 0;
int displayLastCount = 0;

static void IRAM_ATTR displayBtnIsr() {
    unsigned long t = millis();
    if (t - displayBtnAt > 250UL) { displayBtnAt = t; displayBtnFlag = true; }
}

static const int DISPLAY_ROWS = 12;
String displayRowCache[DISPLAY_ROWS];

// JD9853 register init, Waveshare 01_gfx_helloworld (ESP32-C6-Touch-LCD-1.47 demo package).
static void lcdRegInit() {
    static const uint8_t ops[] = {
        BEGIN_WRITE, WRITE_COMMAND_8, 0x11, END_WRITE,
        DELAY, 120,
        BEGIN_WRITE,
        WRITE_C8_D16, 0xDF, 0x98, 0x53,
        WRITE_C8_D8, 0xB2, 0x23,
        WRITE_COMMAND_8, 0xB7, WRITE_BYTES, 4, 0x00, 0x47, 0x00, 0x6F,
        WRITE_COMMAND_8, 0xBB, WRITE_BYTES, 6, 0x1C, 0x1A, 0x55, 0x73, 0x63, 0xF0,
        WRITE_C8_D16, 0xC0, 0x44, 0xA4,
        WRITE_C8_D8, 0xC1, 0x16,
        WRITE_COMMAND_8, 0xC3, WRITE_BYTES, 8, 0x7D, 0x07, 0x14, 0x06, 0xCF, 0x71, 0x72, 0x77,
        WRITE_COMMAND_8, 0xC4, WRITE_BYTES, 12,
        0x00, 0x00, 0xA0, 0x79, 0x0B, 0x0A, 0x16, 0x79, 0x0B, 0x0A, 0x16, 0x82,
        WRITE_COMMAND_8, 0xC8, WRITE_BYTES, 32,
        0x3F, 0x32, 0x29, 0x29, 0x27, 0x2B, 0x27, 0x28, 0x28, 0x26, 0x25, 0x17, 0x12, 0x0D, 0x04, 0x00,
        0x3F, 0x32, 0x29, 0x29, 0x27, 0x2B, 0x27, 0x28, 0x28, 0x26, 0x25, 0x17, 0x12, 0x0D, 0x04, 0x00,
        WRITE_COMMAND_8, 0xD0, WRITE_BYTES, 5, 0x04, 0x06, 0x6B, 0x0F, 0x00,
        WRITE_C8_D16, 0xD7, 0x00, 0x30,
        WRITE_C8_D8, 0xE6, 0x14,
        WRITE_C8_D8, 0xDE, 0x01,
        WRITE_COMMAND_8, 0xB7, WRITE_BYTES, 5, 0x03, 0x13, 0xEF, 0x35, 0x35,
        WRITE_COMMAND_8, 0xC1, WRITE_BYTES, 3, 0x14, 0x15, 0xC0,
        WRITE_C8_D16, 0xC2, 0x06, 0x3A,
        WRITE_C8_D16, 0xC4, 0x72, 0x12,
        WRITE_C8_D8, 0xBE, 0x00,
        WRITE_C8_D8, 0xDE, 0x02,
        WRITE_COMMAND_8, 0xE5, WRITE_BYTES, 3, 0x00, 0x02, 0x00,
        WRITE_COMMAND_8, 0xE5, WRITE_BYTES, 3, 0x01, 0x02, 0x00,
        WRITE_C8_D8, 0xDE, 0x00,
        WRITE_C8_D8, 0x35, 0x00,
        WRITE_C8_D8, 0x3A, 0x05,
        WRITE_COMMAND_8, 0x2A, WRITE_BYTES, 4, 0x00, 0x22, 0x00, 0xCD,
        WRITE_COMMAND_8, 0x2B, WRITE_BYTES, 4, 0x00, 0x00, 0x01, 0x3F,
        WRITE_C8_D8, 0xDE, 0x02,
        WRITE_COMMAND_8, 0xE5, WRITE_BYTES, 3, 0x00, 0x02, 0x00,
        WRITE_C8_D8, 0xDE, 0x00,
        WRITE_C8_D8, 0x36, 0x00,
        WRITE_COMMAND_8, 0x21,
        END_WRITE,
        DELAY, 10,
        BEGIN_WRITE, WRITE_COMMAND_8, 0x29, END_WRITE
    };
    lcdBus->batchOperation(ops, sizeof(ops));
}

// U8g2 fonts (Latin-1, UTF-8): accents straight through, clean edges even at large sizes.
#define LF_OK     u8g2_font_logisoso42_tr
#define LF_WORD   u8g2_font_helvB24_tf
#define LF_LABEL  u8g2_font_helvB18_tf
#define LF_TEXT   u8g2_font_helvB14_tf
#define LF_SMALL  u8g2_font_helvB12_tf
#define LF_TINY   u8g2_font_helvB08_tf
#define LF_NUM_L  u8g2_font_logisoso42_tn
#define LF_NUM_M  u8g2_font_logisoso28_tn

static void lcdUseFont(const uint8_t* f) {
    lcd->setFont(f);
    lcd->setTextSize(1);
}

static void displaySetBacklight(uint8_t level) {
    if (level == displayBlLevel) return;
    displayBlLevel = level;
    ledcWrite(LCD_BL_PIN, level);
}

static void displayWake(unsigned long ms) {
    unsigned long until = millis() + ms;
    if ((long)(until - displayBrightUntil) > 0) displayBrightUntil = until;
    displaySetBacklight(DISPLAY_BL_ON);
}

// Motion wake: raising the device to viewing pose opens a window during which three
// taps within 1.2 s light the screen. Neither one alone is enough.
// While lit, the same three taps turn the screen off.
static volatile bool imuTapTriple = false;
static volatile bool imuUpright = false;      // latest calm sample: the device is upright
static volatile unsigned long imuRaiseAt = 0;
static uint8_t imuAddr = 0;

static bool imuWrite(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(imuAddr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static bool imuRead(uint8_t reg, uint8_t* buf, size_t n) {
    Wire.beginTransmission(imuAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(imuAddr, (uint8_t)n) != n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
    return true;
}

// Acceleration in milli-g, +-8 g -> 4096 LSB/g.
static bool imuReadMg(int* x, int* y, int* z) {
    uint8_t raw[6];
    if (!imuRead(0x35, raw, 6)) return false;
    *x = (int)((int16_t)(raw[0] | (raw[1] << 8))) * 1000 / 4096;
    *y = (int)((int16_t)(raw[2] | (raw[3] << 8))) * 1000 / 4096;
    *z = (int)((int16_t)(raw[4] | (raw[5] << 8))) * 1000 / 4096;
    return true;
}

static void imuNoteTap(int peak) {
    static uint8_t n = 0;
    static unsigned long first = 0, prev = 0;
    const unsigned long now = millis();
    if (n > 0 && (now - prev > IMU_TAP_GAP_MAX_MS || now - first > IMU_TAP_WINDOW_MS)) n = 0;
    if (n > 0 && now - prev < IMU_TAP_GAP_MIN_MS) return;
    if (n == 0) first = now;
    n++;
    prev = now;
    Serial.printf("[TAP] %u/3 %d mg\n", n, peak);
    if (n >= 3) {
        n = 0;
        // Just the fact of three taps. displayService decides light or dark: lighting
        // needs the raise, turning off does not (the device is already in hand).
        imuTapTriple = true;
    }
}

// A raise alone does not wake: it opens the window for taps.
// The device is upright in a pocket too, so the pose must be something else for 1 s first.
static void imuNoteTilt(int x, int y, int z, unsigned long now) {
#if IMU_RAISE_ENABLE
    static unsigned long inPoseSince = 0, outPoseSince = 0;
    static bool armed = false;
    // Upright = gravity on the long axis of the device and not on the display normal.
    // Covers both straight upright and tilted for viewing; lying on a table does not qualify.
    const int up = abs(x) > abs(y) ? x : y;             // long axis: the device "up"
    const bool pose = abs(up) >= IMU_RAISE_UP_MG && abs(z) <= IMU_RAISE_FLAT_MG;
    if (!pose) {
        inPoseSince = 0;
        imuUpright = false;                             // tilted or flat: taps do not count
        if (outPoseSince == 0) outPoseSince = now;
        if (now - outPoseSince >= IMU_RAISE_AWAY_MS) armed = true;
        return;
    }
    outPoseSince = 0;
    if (inPoseSince == 0) inPoseSince = now;
    if (now - inPoseSince < IMU_RAISE_STABLE_MS) return;
    imuUpright = true;
    imuRaiseAt = now;                                   // freshness: the pose is read from calm samples only
    if (!armed) return;
    armed = false;
    Serial.printf("[RAISE] x=%d y=%d z=%d mg - now tap 3 times\n", x, y, z);
#endif
}

static void touchPoll(unsigned long now);
static void i2cStart();

static void imuTask(void*) {
    bool inSpike = false;
    bool reject = false;
    unsigned long spikeAt = 0;
    int peak = 0;
    uint8_t tiltDiv = 0;
    for (;;) {
        int x = 0, y = 0, z = 0;
        const unsigned long now = millis();
        if (imuReadMg(&x, &y, &z)) {
            const int mag = (int)sqrtf((float)x * x + (float)y * y + (float)z * z);
            if (reject) {
                if (mag <= IMU_TAP_LOW_MG) reject = false;
            } else if (!inSpike) {
                if (mag >= IMU_TAP_HIGH_MG) {
                    inSpike = true;
                    spikeAt = now;
                    peak = mag;
                }
            } else {
                if (mag > peak) peak = mag;
                const unsigned long dt = now - spikeAt;
                if (mag <= IMU_TAP_LOW_MG) {
                    inSpike = false;
                    if (dt <= IMU_TAP_MAX_MS) imuNoteTap(peak);
                } else if (dt > IMU_TAP_MAX_MS) {
                    inSpike = false;
                    reject = true;
                }
            }
            // Pose only from a calm sample: walking spikes say nothing about tilt.
            if (((++tiltDiv) & 3) == 0 && !inSpike && mag > 800 && mag < 1200) imuNoteTilt(x, y, z, now);
        }
        touchPoll(now);   // same thread: two tasks on one I2C bus corrupt the reads
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// Touch AXS5106L: while dark only a hold over 5 s wakes it (a pocket must not),
// while lit a swipe browses pages (a tap does nothing: pockets and sloppy hits).
static volatile bool touchHoldWake = false;
static volatile int8_t touchSwipe = 0;     // +1 = forward, -1 = back
static bool touchPresent = false;

// Returns true while a finger is on the screen; x and y are panel pixels (-1 if unknown).
// INT is not used as a condition: on some panels it only pulses and does not stay low.
// Called only from the sensor task, so I2C never overlaps with the IMU.
static bool touchPoint(int* x, int* y) {
    *x = -1;
    *y = -1;
    const bool intLow = digitalRead(TOUCH_INT_PIN) == LOW;
    if (!touchPresent) return intLow;
    static bool useStop = false;        // some panels dislike a repeated start
    uint8_t b[8] = {0};
    bool ok = false;
    for (int attempt = 0; attempt < 2 && !ok; attempt++) {
        Wire.beginTransmission(TOUCH_ADDR);
        Wire.write((uint8_t)0x01);
        if (Wire.endTransmission(useStop) == 0 &&
            Wire.requestFrom((uint8_t)TOUCH_ADDR, (uint8_t)8) >= 6) {
            for (int i = 0; i < 8 && Wire.available(); i++) b[i] = (uint8_t)Wire.read();
            ok = true;
        } else {
            useStop = !useStop;         // try the other way on the next round
        }
    }
#if TOUCH_DEBUG
    static unsigned long lastDbg = 0;
    if (millis() - lastDbg > 150 && (intLow || (ok && b[1] != 0))) {
        lastDbg = millis();
        if (ok) {
            Serial.printf("[TOUCH] INT=%d raw %02X %02X %02X %02X %02X %02X %02X %02X\n",
                          intLow ? 0 : 1, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
        } else {
            Serial.printf("[TOUCH] INT=%d I2C read failed\n", intLow ? 0 : 1);
        }
    }
#endif
    if (!ok) return intLow;
    if (b[1] == 0 || b[1] > 5) return false;
    const int px = ((b[2] & 0x0F) << 8) | b[3];
    const int py = ((b[4] & 0x0F) << 8) | b[5];
    if (px > 0 && py > 0 && px <= 400 && py <= 400) { *x = px; *y = py; }
    return true;
}

static void touchPoll(unsigned long now) {
    static unsigned long downAt = 0;
    static bool held5s = false;
    static int x0 = -1, y0 = -1, xLast = -1, yLast = -1;
    {
        int x = -1, y = -1;
        const bool down = touchPoint(&x, &y);
        if (down) {
            if (downAt == 0) {
                downAt = now;
                held5s = false;
                x0 = x;
                y0 = y;
            }
            if (x >= 0) { xLast = x; yLast = y; }
            if (x0 < 0 && x >= 0) { x0 = x; y0 = y; }
            if (!held5s && now - downAt >= TOUCH_HOLD_MS) {
                held5s = true;
                touchHoldWake = true;
                Serial.println("[TOUCH] 5 s hold");
            }
        } else if (downAt != 0) {
            const unsigned long held = now - downAt;
            const bool haveXY = x0 >= 0 && xLast >= 0;
            const int dx = haveXY ? xLast - x0 : 0;
            const int dy = haveXY ? yLast - y0 : 0;
            downAt = 0;
            x0 = xLast = y0 = yLast = -1;
            static unsigned long lastSwipeMs = 0;
            const bool quiet = now - lastSwipeMs >= TOUCH_SWIPE_GAP_MS;
            if (held5s || !quiet) {
                // the hold was already handled, or the previous drag is too recent
            } else if (haveXY && held <= TOUCH_SWIPE_MAX_MS &&
                       (abs(dx) >= TOUCH_SWIPE_MIN_PX || abs(dy) >= TOUCH_SWIPE_MIN_PX)) {
                // The long axis decides: panel rotation is not the same as finger direction.
                const int d = abs(dx) >= abs(dy) ? dx : dy;
                touchSwipe = (d > 0) ? TOUCH_SWIPE_FORWARD : -TOUCH_SWIPE_FORWARD;
                lastSwipeMs = now;
                Serial.printf("[SWIPE] dx=%d dy=%d %lu ms\n", dx, dy, held);
            } else if (!haveXY && held >= 60 && held <= TOUCH_SWIPE_MAX_MS) {
                // Fallback: without coordinates the direction is unknown, so a drag goes forward.
                touchSwipe = TOUCH_SWIPE_FORWARD;
                lastSwipeMs = now;
                Serial.printf("[SWIPE] no coordinates, %lu ms -> next page\n", held);
            }
        }
    }
}

static void imuStart() {
    i2cStart();
    const uint8_t cand[2] = {0x6B, 0x6A};
    for (uint8_t a : cand) {
        imuAddr = a;
        imuWrite(0x60, 0xB0);
        delay(20);
        uint8_t id = 0;
        if (!imuRead(0x00, &id, 1) || id != 0x05) continue;
        imuWrite(0x02, 0x40);          // auto-increment address, little-endian
        imuWrite(0x03, 0x25);          // accelerometer +-8 g, 250 Hz
        imuWrite(0x04, 0x00);          // gyro off
        imuWrite(0x08, 0x01);          // accelerometer only
        delay(20);
        int x = 0, y = 0, z = 0;
        imuReadMg(&x, &y, &z);
        Serial.printf("[IMU] QMI8658 0x%02X rest x=%d y=%d z=%d mg\n", a, x, y, z);
        xTaskCreate(imuTask, "imu", 3072, nullptr, 1, nullptr);
        return;
    }
    imuAddr = 0;
    Serial.println("[IMU] QMI8658 not responding");
}

// Wire.begin only once: touch and IMU share the same bus and the same thread.
static void i2cStart() {
    static bool done = false;
    if (done) return;
    done = true;
    Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
    Wire.setClock(400000);
}

static void touchStart() {
    i2cStart();
    pinMode(TOUCH_INT_PIN, INPUT_PULLUP);
    pinMode(TOUCH_RST_PIN, OUTPUT);
    digitalWrite(TOUCH_RST_PIN, LOW);
    delay(20);
    digitalWrite(TOUCH_RST_PIN, HIGH);
    delay(150);                         // AXS5106L needs time after a reset
    for (int i = 0; i < 5 && !touchPresent; i++) {
        Wire.beginTransmission(TOUCH_ADDR);
        touchPresent = (Wire.endTransmission() == 0);
        if (!touchPresent) delay(30);
    }
    if (!touchPresent) {                // some boards answer at a different address
        Wire.beginTransmission((uint8_t)0x3B);
        if (Wire.endTransmission() == 0) Serial.println("[TOUCH] responds at address 0x3B");
    }
    Serial.printf("[TOUCH] AXS5106L %s, INT idles %s\n",
                  touchPresent ? "0x63 OK" : "NOT RESPONDING",
                  digitalRead(TOUCH_INT_PIN) == HIGH ? "high" : "low");
}

static int lcdTextWidth(const String& s) {
    if (s.length() == 0) return 0;
    int16_t x1, y1;
    uint16_t w, h;
    lcd->getTextBounds(s.c_str(), 0, 100, &x1, &y1, &w, &h);
    return (int)w;
}

// Shorten one UTF-8 character at a time until it fits maxW pixels. Set the font first.
static String lcdFit(const String& s, int maxW) {
    String t = s;
    while (t.length() > 0 && lcdTextWidth(t) > maxW) {
        int n = t.length() - 1;
        while (n > 0 && (((uint8_t)t[n]) & 0xC0) == 0x80) n--;
        t.remove(n);
    }
    return t;
}

// Baseline so the height of the digit "0" sits centred in the box (digit fonts have no letters).
static int lcdBaseline(int y, int h) {
    int16_t x1, y1;
    uint16_t w, ch;
    lcd->getTextBounds("0", 0, 100, &x1, &y1, &w, &ch);
    return y + (h + (int)ch) / 2;
}

static void lcdPrintAt(const String& s, int x, int base, uint16_t fg) {
    lcd->setTextColor(fg);
    lcd->setCursor(x, base);
    lcd->print(s);
}

static uint16_t lcdMix(uint16_t a, uint16_t b, int t) {
    const int ar = (a >> 11) & 31, ag = (a >> 5) & 63, ab = a & 31;
    const int br = (b >> 11) & 31, bg = (b >> 5) & 63, bb = b & 31;
    return (uint16_t)(((ar + (br - ar) * t / 255) << 11) | ((ag + (bg - ag) * t / 255) << 5) | (ab + (bb - ab) * t / 255));
}

static void lcdGradient(int x, int y, int w, int h, uint16_t top, uint16_t bottom) {
    for (int i = 0; i < h; i++) lcd->drawFastHLine(x, y + i, w, lcdMix(top, bottom, h > 1 ? i * 255 / (h - 1) : 0));
}

// Card with a shadow. Takes w+2 x h+3 of space.
static void lcdCard(int x, int y, int w, int h, int r, uint16_t fill) {
    lcd->fillRoundRect(x + 2, y + 3, w, h, r, LCOL_SHADOW);
    lcd->fillRoundRect(x, y, w, h, r, fill);
    lcd->drawRoundRect(x, y, w, h, r, lcdMix(fill, 0xFFFF, 45));
}

// Glowing text: two fading rings in the halo colour, a bright core on top. The font is set here.
static void lcdGlowText(const uint8_t* f, const String& s, int cx, int base, uint16_t core, uint16_t halo, uint16_t bg) {
    lcdUseFont(f);
    const int x = cx - lcdTextWidth(s) / 2;
    static const int8_t outer[8][2] = {{-2, 0}, {2, 0}, {0, -2}, {0, 2}, {-2, -1}, {2, 1}, {-1, 2}, {1, -2}};
    static const int8_t inner[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
    const uint16_t g2 = lcdMix(bg, halo, 80), g1 = lcdMix(bg, halo, 170);
    for (auto& o : outer) lcdPrintAt(s, x + o[0], base + o[1], g2);
    for (auto& o : inner) lcdPrintAt(s, x + o[0], base + o[1], g1);
    lcdPrintAt(s, x, base, core);
}

static void lcdIconBle(int cx, int cy, uint16_t c) {
    for (int d = 0; d < 2; d++) {
        lcd->drawLine(cx + d, cy - 10, cx + d, cy + 10, c);
        lcd->drawLine(cx + d, cy - 10, cx + 6 + d, cy - 5, c);
        lcd->drawLine(cx + 6 + d, cy - 5, cx - 6 + d, cy + 5, c);
        lcd->drawLine(cx + d, cy + 10, cx + 6 + d, cy + 5, c);
        lcd->drawLine(cx + 6 + d, cy + 5, cx - 6 + d, cy - 5, c);
    }
}

static void lcdIconWifi(int cx, int cy, uint16_t c) {
    lcd->fillArc(cx, cy + 8, 18, 15, 225, 315, c);
    lcd->fillArc(cx, cy + 8, 12, 9, 225, 315, c);
    lcd->fillCircle(cx, cy + 6, 3, c);
}

// Satellite 30x24 for the top bar: green = GPS fix now, red = no signal.
static void lcdIconSat(int cx, int cy, uint16_t c) {
    lcd->fillRoundRect(cx - 15, cy - 5, 9, 9, 1, c);
    lcd->fillRoundRect(cx + 7, cy - 5, 9, 9, 1, c);
    lcd->drawFastHLine(cx - 6, cy - 1, 3, c);
    lcd->drawFastHLine(cx + 4, cy - 1, 3, c);
    lcd->fillRoundRect(cx - 3, cy - 7, 7, 13, 2, c);
    lcd->drawFastVLine(cx, cy + 6, 3, c);
    lcd->fillCircle(cx, cy + 10, 2, c);
}

// Battery 34x15 plus knob, 0-5 bars (20 % per bar).
static void lcdIconBattery(int x, int y, int bars, uint16_t c) {
    const uint16_t frame = bars > 0 ? 0xFFFF : LCOL_DIM;
    lcd->drawRoundRect(x, y, 34, 16, 4, frame);
    lcd->drawRoundRect(x + 1, y + 1, 32, 14, 3, frame);
    lcd->fillRoundRect(x + 34, y + 4, 3, 8, 1, frame);
    for (int i = 0; i < bars; i++) lcd->fillRect(x + 3 + i * 6, y + 3, 5, 10, c);
}

static bool displayChanged(int idx, const String& key) {
    if (idx < 0 || idx >= DISPLAY_ROWS) return false;
    if (displayRowCache[idx] == key) return false;
    displayRowCache[idx] = key;
    return true;
}

// Counter card: large (icon + name on top, glowing number below) or small (icon left, number right).
static void displayCounter(int idx, int x, int y, int w, int h, bool big, bool wifi, int value) {
    const String v = String(value);
    if (!displayChanged(idx, v + '\x1F' + String(y) + ',' + String(h))) return;
    lcd->fillRect(x, y, w + 2, h + 3, LCOL_BG);
    lcdCard(x, y, w, h, 10, LCOL_CARD);
    const uint16_t ic = wifi ? LCOL_CYAN : 0x5D5F;
    if (big) {
        if (wifi) lcdIconWifi(x + 18, y + 16, ic); else lcdIconBle(x + 18, y + 18, ic);
        lcdUseFont(LF_SMALL);
        lcdPrintAt(wifi ? "WiFi" : "BLE", x + 34, lcdBaseline(y + 6, 24), LCOL_DIM);
        lcdUseFont(LF_NUM_L);
        const int base = lcdBaseline(y + 34, h - 40);
        lcdGlowText(LF_NUM_L, v, x + w / 2, base, 0xFFFF, ic, LCOL_CARD);
    } else {
        if (wifi) lcdIconWifi(x + 18, y + h / 2 - 4, ic); else lcdIconBle(x + 16, y + h / 2, ic);
        lcdUseFont(LF_NUM_M);
        lcdPrintAt(v, x + 36 + (w - 40 - lcdTextWidth(v)) / 2, lcdBaseline(y, h), 0xFFFF);
    }
}

int displayLayout = -1;
uint16_t displayGpsIconCol = 0x0001;
int displayBatKey = -1;

static uint16_t displayLevelColor(uint8_t level) {
    if (level >= 3) return LCOL_RED;
    if (level == 2) return LCOL_ORANGE;
    if (level == 1) return LCOL_YELLOW;
    return LCOL_DIM;
}

static String displayAge(unsigned long ms) {
    unsigned long s = ms / 1000UL;
    if (s < 15) return "now";
    if (s < 60) return String(s) + " s";
    if (s < 3600) return String(s / 60) + " min";
    return String(s / 3600) + " h";
}

static String displayDeviceName(const String& id, const TrackingInfo* info) {
    if (id.endsWith("-TRACKER")) return id.substring(0, id.length() - 8);
    if (info && info->name.length() > 0 && info->name != "Unknown") return info->name;
    if (info) return info->type == "WiFi" ? String("WiFi device") : String("BLE device");
    return "Unknown";
}

// Full MAC in upper case on its own row; identifiers without a MAC (trackers) -> empty.
static String displayMac(const String& id) {
    if (id.length() < 17 || id[2] != ':' || id[5] != ':') return String();
    String m = id.substring(0, 17);
    m.toUpperCase();
    return m;
}

void displayInit() {
    lcdBus = new Arduino_HWSPI(LCD_DC_PIN, LCD_CS_PIN, SD_SCK, SD_MOSI, SD_MISO, &SPI, true);
    lcd = new Arduino_ST7789(lcdBus, LCD_RST_PIN, 0, false, 172, 320, 34, 0, 34, 0);
    if (!lcd->begin(DISPLAY_SPI_HZ)) {
        Serial.println("[LCD] begin FAILED");
        return;
    }
    lcdRegInit();
    lcd->setRotation(DISPLAY_ROTATION);
    lcd->invertDisplay(true);
    lcd->fillScreen(LCOL_BG);
    lcd->setUTF8Print(true);
    lcd->setTextWrap(false);
    digitalWrite(SD_CS, HIGH);
    ledcAttach(LCD_BL_PIN, 5000, 8);
    displayBlLevel = 0;
    displayReady = true;
#if DISPLAY_DARK_ON_BOOT
    ledcWrite(LCD_BL_PIN, 0);          // dark until BOOT, taps, a raise, touch or an alarm
    displayBrightUntil = 0;
#else
    displayWake(DISPLAY_DIM_AFTER_MS);
    lcdGradient(0, 0, 172, 320, LCOL_HEAD, LCOL_BG);
    lcdUseFont(LF_WORD);
    lcdGlowText(LF_WORD, "AFOSCA", 86, lcdBaseline(130, 40), 0xFFFF, LCOL_CYAN, lcdMix(LCOL_HEAD, LCOL_BG, 110));
    lcdUseFont(LF_SMALL);
    lcdPrintAt("starting...", 86 - lcdTextWidth("starting...") / 2, lcdBaseline(180, 20), LCOL_DIM);
#endif
    pinMode(DISPLAY_WAKE_BTN_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(DISPLAY_WAKE_BTN_PIN), displayBtnIsr, FALLING);
    touchStart();   // before imuStart: the sensor task reads touch as soon as it runs
    imuStart();
    Serial.println("[LCD] JD9853 172x320 OK: wake by BOOT, raise + 3 taps, or 5 s touch");
}

void displayService() {
    if (imuTapTriple) {
        imuTapTriple = false;
        const unsigned long tapNow = millis();
        // Lighting and turning off both need the upright pose: knocks in a pocket or
        // on a table must do neither.
        const bool upright = imuUpright && imuRaiseAt != 0 &&
                             tapNow - imuRaiseAt <= IMU_RAISE_WINDOW_MS;
        if (!displayReady) {
        } else if (!upright) {
            Serial.printf("[TAP] 3 taps but device not upright (last upright %lu ms ago)\n",
                          imuRaiseAt == 0 ? 0UL : tapNow - imuRaiseAt);
        } else if (displayBlLevel != DISPLAY_BL_DIM) {
            // While lit the same upright + 3 taps turns it off. The mute keeps a phone or
            // the alarm blink from relighting it at once; a new alarm still wakes it.
            displayBrightUntil = 0;
            displayTapOffUntil = tapNow + DISPLAY_TAP_OFF_MS;
            displaySetBacklight(DISPLAY_BL_DIM);
            Serial.println("[TAP] screen off (upright + 3 taps)");
        } else {
            displayTapOffUntil = 0;
            displayWake(DISPLAY_DIM_AFTER_MS);
            Serial.println("[TAP] wake (upright + 3 taps)");
        }
    }
    if (touchHoldWake) {
        touchHoldWake = false;
        if (displayReady) displayWake(DISPLAY_DIM_AFTER_MS);
    }
    if (!displayReady || sdBusy) return;
    unsigned long now = millis();
    bool btn = false;
    int step = 0;
    if (displayBtnFlag) { displayBtnFlag = false; btn = true; step = 1; }
    if (touchSwipe != 0) {
        const int sw = touchSwipe;
        touchSwipe = 0;
        if (displayBlLevel != DISPLAY_BL_DIM) { btn = true; step = sw; }   // while dark a swipe does nothing
    }
    if (!btn && displayLastDraw != 0 && safeTimeDiff(now, displayLastDraw) < DISPLAY_REFRESH_MS) return;
    displayLastDraw = now;

    const bool apClient = WiFi.softAPgetStationNum() > 0;

    // Alarming: RAM plus levels kept from the card, without own devices and routers
    struct Hit { String id; const TrackingInfo* info; uint8_t level; };
    std::vector<Hit> hits;
    hits.reserve(8);
    int nBle = 0, nWifi = 0;
    for (auto& kv : potentialFollowers) {
        const TrackingInfo& in = kv.second;
        if (in.isRouter || whitelistHit(kv.first)) continue;
        if (safeTimeDiff(now, in.lastSeen) < 120000UL) {
            if (in.type == "WiFi") nWifi++; else nBle++;
        }
        uint8_t lv = in.alertLevel;
        uint8_t pl = persistedAlertFor(kv.first);
        if (pl > lv) lv = pl;
        if (lv >= 1) hits.push_back({kv.first, &in, lv});
    }
    for (auto& kv : persistedAlertLevel) {
        if (kv.second >= 1 && potentialFollowers.find(kv.first) == potentialFollowers.end() && !whitelistHit(kv.first))
            hits.push_back({kv.first, nullptr, kv.second});
    }
    std::sort(hits.begin(), hits.end(), [](const Hit& a, const Hit& b) {
        if (a.level != b.level) return a.level > b.level;
        if ((a.info != nullptr) != (b.info != nullptr)) return a.info != nullptr;
        if (!a.info) return false;
        return (long)(a.info->lastSeen - b.info->lastSeen) > 0;
    });
    const uint8_t top = hits.empty() ? 0 : hits[0].level;
    const int count = (int)hits.size();

    // Big alarm state only if the device was heard within 5 min; older ones are "in memory".
    uint8_t topActive = 0;
    for (const Hit& h : hits) {
        if (h.info && safeTimeDiff(now, h.info->lastSeen) < 300000UL && h.level > topActive) topActive = h.level;
    }
    const bool hasBig = topActive > 0;
    const int firstDev = hasBig ? 0 : 1;             // page where the device cards start
    const int pages = count + (hasBig ? 1 : 2);      // devices + OK page + status page

    // Wake: BOOT button, a new or risen alarm, walk feedback, phone
    const bool wasDark = displayBlLevel == DISPLAY_BL_DIM;
    const bool tapMuted = (long)(now - displayTapOffUntil) < 0;
    if (btn) {
        if (!wasDark && step != 0) displayPage = (displayPage + step + pages) % pages;
        displayTapOffUntil = 0;
        displayWake(DISPLAY_DIM_AFTER_MS);
    }
    // Alarms restored from the card do not light the screen at boot.
    static bool displayFirstPass = true;
    if (displayFirstPass) {
        displayFirstPass = false;
        displayLastTop = topActive;
        displayLastCount = count;
    }
    if (topActive > displayLastTop || count > displayLastCount) {
        displayPage = 0;
        displayTapOffUntil = 0;   // a new alarm overrides a manual off
        displayWake(DISPLAY_DIM_AFTER_MS);
    }
    displayLastTop = topActive;
    displayLastCount = count;
    if (alertFxActive) {
        displayAlertUntil = alertFxStart + 60000UL;
        if (!tapMuted) displayWake(60000UL);
    }
    if (apClient && !tapMuted) displayWake(10000UL);
    if ((long)(now - displayBrightUntil) > 0) displaySetBacklight(DISPLAY_BL_DIM);
    if (displayBlLevel == 0) return;   // backlight off: the panel keeps the image, no pointless SPI traffic
    if (displayPage >= pages || displayPage < 0) displayPage = 0;
    const bool showInfo = displayPage == pages - 1;
    const bool showOk = !showInfo && !hasBig && displayPage == 0;
    const int devIdx = displayPage - firstDev;

    // ---- Top bar: glowing AFOSCA, GPS satellite, battery ----
    // Same as the app header: green text with a green glow. Level 3 turns it red.
    const uint16_t halo = topActive >= 3 ? LCOL_RED : LCOL_APPGR;
    const uint16_t core = topActive >= 3 ? 0xFFFF : lcdMix(LCOL_APPGR, 0xFFFF, 70);
    const bool topRedrawn = displayChanged(0, String(halo));
    if (topRedrawn) {
        lcdGradient(0, 0, 172, 36, LCOL_HEAD, LCOL_BG);
        lcdUseFont(LF_TEXT);
        // The satellite takes 0..36 and the battery 124..172: centre the name between them.
        const int tw = lcdTextWidth("AFOSCA");
        int cx = 80;
        if (cx + tw / 2 > 120) cx = 120 - tw / 2;
        if (cx - tw / 2 < 40) cx = 40 + tw / 2;
        lcdGlowText(LF_TEXT, "AFOSCA", cx, lcdBaseline(0, 36), core, halo, LCOL_HEAD);
    }
    const uint16_t gpsCol = gpsValid ? LCOL_GREEN : LCOL_RED;
    if (topRedrawn || gpsCol != displayGpsIconCol) {
        displayGpsIconCol = gpsCol;
        lcdGradient(0, 0, 36, 36, LCOL_HEAD, LCOL_BG);
        lcdIconSat(18, 17, gpsCol);
    }
    const uint16_t batCol = batPercent < 0 ? LCOL_DIM : (batPercent > 50 ? LCOL_GREEN : (batPercent > 20 ? LCOL_YELLOW : LCOL_RED));
    const int batBars = batPercent <= 0 ? 0 : (batPercent >= 100 ? 5 : (batPercent + 19) / 20);
    const int batKey = batBars * 65536 + batCol;
    if (topRedrawn || batKey != displayBatKey) {
        displayBatKey = batKey;
        lcdGradient(124, 0, 48, 36, LCOL_HEAD, LCOL_BG);
        lcdIconBattery(128, 10, batBars, batCol);
    }

    // ---- Bottom bar message: only what needs attention ----
    String msg;
    uint16_t msgBg = LCOL_CARD, msgFg = 0xFFFF;
    if (batCriticalStop) { msg = "Battery empty - charge"; msgBg = LCOL_RED; }
    else if (!sdReady) { msg = "SD ERROR"; msgBg = LCOL_RED; }
    else if (safeShutdownReady) { msg = "Safe to power off"; msgBg = LCOL_GREEN; msgFg = 0x0000; }
    else if (apClient) { msg = "Phone connected"; msgBg = LCOL_BLUE; }
    else if (pages > 2) { msg = String(displayPage + 1) + " / " + String(pages) + "   >"; msgFg = LCOL_DIM; }
    else if (count == 1 && hits[0].info) { msg = "signal " + String(hits[0].info->lastRSSI) + " dBm"; msgFg = LCOL_DIM; }

    // Layout changed: clear everything below the top bar once
    const int layout = (showInfo ? 4 : (showOk ? 0 : 1)) | (msg.length() > 0 ? 2 : 0);
    if (layout != displayLayout) {
        displayLayout = layout;
        lcd->fillRect(0, 36, 172, 284, LCOL_BG);
        for (int i = 1; i < DISPLAY_ROWS; i++) displayRowCache[i] = "";
    }

    if (showInfo) {
        // Status page: SD, battery, satellites, uptime
        const unsigned long upS = millis() / 1000UL;
        const String sd = sdReady ? String("OK") : String("ERROR");
        const String bat = batPercent < 0 ? String("?") : (String(batVolts, 2) + " V  " + String(batPercent) + " %");
        const String sat = gps.satellites.isValid() ? String(gps.satellites.value()) : String("-");
        const String up = upS >= 3600UL ? (String(upS / 3600UL) + " h " + String((upS % 3600UL) / 60UL) + " min")
                                        : (String(upS / 60UL) + " min");
        if (displayChanged(1, sd + '\x1F' + bat + '\x1F' + sat + '\x1F' + up)) {
            lcd->fillRect(0, 38, 172, 168, LCOL_BG);
            lcdCard(4, 40, 162, 164, 10, LCOL_CARD);
            lcdUseFont(LF_LABEL);
            lcdPrintAt("STATUS", 16, lcdBaseline(44, 24), LCOL_CYAN);
            const char* lab[4] = {"SD", "battery", "sat", "uptime"};
            const String val[4] = {sd, bat, sat, up};
            lcdUseFont(LF_SMALL);
            for (int i = 0; i < 4; i++) {
                const int by = lcdBaseline(74 + i * 30, 22);
                lcdPrintAt(lab[i], 16, by, LCOL_DIM);
                lcdPrintAt(lcdFit(val[i], 96), 154 - lcdTextWidth(lcdFit(val[i], 96)), by,
                           (i == 0 && !sdReady) ? LCOL_RED : 0xFFFF);
            }
        }
    } else if (showOk) {
        // Green glow ring and OK
        const String sub = count > 0 ? (String(count) + " in memory") : String("no followers");
        if (displayChanged(1, "ok" + sub)) {
            lcd->fillRect(0, 38, 172, 168, LCOL_BG);
            lcd->fillArc(86, 116, 63, 58, 0, 360, lcdMix(LCOL_BG, LCOL_GREEN, 60));
            lcd->fillArc(86, 116, 57, 51, 0, 360, LCOL_GREEN);
            lcd->fillArc(86, 116, 50, 48, 0, 360, lcdMix(LCOL_BG, LCOL_GREEN, 60));
            lcdUseFont(LF_OK);
            lcdGlowText(LF_OK, "OK", 86, lcdBaseline(86, 60), 0xFFFF, LCOL_GREEN, LCOL_BG);
            lcdUseFont(LF_TEXT);
            lcdPrintAt(sub, 86 - lcdTextWidth(sub) / 2, lcdBaseline(184, 20), LCOL_DIM);
        }
    } else {
        // Otsikkokortti
        if (displayChanged(1, String(hasBig ? (topActive >= 3 ? 3 : 1) : 0))) {
            lcd->fillRect(0, 38, 172, 50, LCOL_BG);
            lcdUseFont(LF_WORD);
            const int base = lcdBaseline(40, 42);
            if (topActive >= 3) {
                lcdCard(4, 40, 162, 42, 10, LCOL_RED);
                lcdGlowText(LF_WORD, "ALARM", 86, base, 0xFFFF, 0xFFFF, LCOL_RED);
            } else if (hasBig) {
                const uint16_t c = displayLevelColor(topActive);
                lcdCard(4, 40, 162, 42, 10, LCOL_CARD);
                lcd->drawRoundRect(4, 40, 162, 42, 10, c);
                lcd->drawRoundRect(5, 41, 160, 40, 9, c);
                lcdGlowText(LF_WORD, "CAUTION", 86, base, 0xFFFF, c, LCOL_CARD);
            } else {
                lcdCard(4, 40, 162, 42, 10, LCOL_CARD);
                lcdUseFont(LF_LABEL);
                lcdGlowText(LF_LABEL, "IN MEMORY", 86, lcdBaseline(40, 42), LCOL_DIM, LCOL_CARD, LCOL_CARD);
            }
        }

        // Level boxes: the count inside the box, the level name below it
        int perLevel[4] = {0, 0, 0, 0};
        for (const Hit& h : hits) perLevel[h.level >= 3 ? 3 : h.level]++;
        static const char* levelName[4] = {"", "Along", "Again", "Follows"};
        for (int lv = 1; lv <= 3; lv++) {
            const int n = perLevel[lv];
            const uint16_t c = n > 0 ? displayLevelColor(lv) : LCOL_CARD;
            if (!displayChanged(8 + lv, String(n) + ',' + String(c))) continue;
            const int bx = 4 + (lv - 1) * 56, by = 92, bw = 52, bh = 32;
            lcd->fillRect(bx, by, bw + 2, bh + 16, LCOL_BG);
            lcd->fillRoundRect(bx + 2, by + 3, bw, bh, 9, LCOL_SHADOW);
            lcd->fillRoundRect(bx, by, bw, bh, 9, c);
            if (n > 0) lcd->fillRoundRect(bx + 3, by + 2, bw - 6, bh / 2 - 2, 7, lcdMix(c, 0xFFFF, 70));
            lcdUseFont(LF_NUM_M);
            const String s = String(n);
            lcdPrintAt(s, bx + (bw - lcdTextWidth(s)) / 2, lcdBaseline(by, bh), n > 0 ? (lv == 3 ? 0xFFFF : 0x0000) : LCOL_DIM);
            lcdUseFont(LF_TINY);
            const String nm = lcdFit(levelName[lv], bw);
            lcdPrintAt(nm, bx + (bw - lcdTextWidth(nm)) / 2, by + bh + 12, n > 0 ? c : LCOL_DIM);
        }

        // Device card: name, full MAC, reason and age; the BOOT button browses
        const Hit& h = hits[(devIdx >= 0 && devIdx < count) ? devIdx : 0];
        const String name = displayDeviceName(h.id, h.info);
        const String mac = displayMac(h.id);
        const uint8_t reason = (h.info && h.info->alertReason >= 1 && h.info->alertReason <= 3) ? h.info->alertReason : h.level;
        const String age = h.info ? displayAge(safeTimeDiff(now, h.info->lastSeen)) : String("in memory");
        const uint16_t lc = displayLevelColor(h.level);
        if (displayChanged(3, name + '\x1F' + mac + '\x1F' + String(reason) + '\x1F' + age + '\x1F' + String(lc))) {
            const int y0 = 138, ch = 68;
            lcd->fillRect(0, y0, 172, ch + 3, LCOL_BG);
            lcdCard(4, y0, 162, ch, 8, LCOL_CARD);
            lcd->fillRoundRect(4, y0, 6, ch, 3, lc);
            lcdUseFont(LF_LABEL);
            lcdPrintAt(lcdFit(name, 146), 16, lcdBaseline(y0 + 3, 22), 0xFFFF);
            lcdUseFont(LF_SMALL);
            if (mac.length() > 0) lcdPrintAt(mac, 16, lcdBaseline(y0 + 26, 18), LCOL_DIM);
            const int ageW = lcdTextWidth(age);
            const int lineY = lcdBaseline(y0 + 46, 18);
            const int room = 136 - ageW;
            const char* why = displayReason(reason);
            if (why[0] != '\0' && room > 16) lcdPrintAt(lcdFit(String(why), room), 16, lineY, lc);
            lcdPrintAt(age, 160 - ageW, lineY, LCOL_DIM);
        }
    }

    // ---- BLE and WiFi counters (2 min, without own devices and routers) ----
    if (showInfo) {
        displayCounter(5, 6, 214, 76, 56, false, false, nBle);
        displayCounter(6, 90, 214, 76, 56, false, true, nWifi);
    } else if (showOk && msg.length() == 0) {
        displayCounter(5, 6, 210, 76, 102, true, false, nBle);
        displayCounter(6, 90, 210, 76, 102, true, true, nWifi);
    } else {
        displayCounter(5, 6, 214, 76, 56, false, false, nBle);
        displayCounter(6, 90, 214, 76, 56, false, true, nWifi);
    }

    // ---- Alapalkki ----
    if (msg.length() > 0 && displayChanged(7, msg + '\x1F' + String(msgBg) + ',' + String(msgFg))) {
        lcd->fillRect(0, 278, 172, 42, LCOL_BG);
        lcdCard(4, 280, 162, 34, 10, msgBg);
        lcdUseFont(LF_TEXT);
        const String t = lcdFit(msg, 150);
        lcdPrintAt(t, 86 - lcdTextWidth(t) / 2, lcdBaseline(280, 34), msgFg);
    }
}
#endif

void setup() {
    Serial.begin(115200);
    setenv("TZ", "EET-2EEST,M3.5.0/3,M10.5.0/4", 1);
    tzset();

    // CS idle immediately. Do NOT neopixelWrite before SPI.begin — C5 RMT steals
    // the GPIO matrix and SD then fails all speeds (was SUCCESS when LED was after SD).
#if AFOSCA_VIBRA_ENABLE
    pinMode(VIBRA_PIN, OUTPUT);
    digitalWrite(VIBRA_PIN, LOW);   // no vibration at boot
#endif
    pinMode(LCD_CS_PIN, OUTPUT);
    digitalWrite(LCD_CS_PIN, HIGH);
    pinMode(LCD_BL_PIN, OUTPUT);
    digitalWrite(LCD_BL_PIN, LOW);   // backlight on only after the panel is initialised
    pinMode(SD_CS, OUTPUT);
    digitalWrite(SD_CS, HIGH);

    delay(1000);  // Give Serial time to initialize
    
    // Test Serial output immediately
    {
        esp_reset_reason_t rr = esp_reset_reason();
        strncpy(bootResetReason, resetReasonStr(rr), sizeof(bootResetReason) - 1);
        preferences.begin("afosca", false);
        prevAliveSec = preferences.getUInt("alive_s", 0);
        String prev = preferences.getString("last_rr", "NONE");
        strncpy(prevResetReason, prev.c_str(), sizeof(prevResetReason) - 1);
        preferences.putString("last_rr", bootResetReason);
        preferences.putUInt("alive_s", 0);
        preferences.end();
    }
    Serial.println();
    Serial.println("========================================");
    Serial.println("AFOSCA V8 (SoftAP) starting...");
    Serial.print("[BOOT] Reset reason: ");
    Serial.println(bootResetReason);
    Serial.print("[BOOT] Prev alive_s=");
    Serial.print(prevAliveSec);
    Serial.print(" prev_rr=");
    Serial.println(prevResetReason);
    Serial.println("========================================");
    Serial.println("Board: Waveshare ESP32-C6-Touch-LCD-1.47 (2.4 GHz only)");
    
    // Initialize SD card - V3.2 METHOD: SPI.begin() BEFORE SD.begin()!
    Serial.println("=== SD CARD INITIALIZATION (V3.2 METHOD) ===");
    Serial.print("  Pins: CS=");
    Serial.print(SD_CS);
    Serial.print(", SCK=");
    Serial.print(SD_SCK);
    Serial.print(", MOSI=");
    Serial.print(SD_MOSI);
    Serial.print(", MISO=");
    Serial.println(SD_MISO);
    
    bool sdInitOk = false;
    
    // Arduino-ESP32 3.3.8 C5: default SPI pins are 6/8/9/10. Custom 0/1/2/3 must
    // attach BEFORE SD.begin(). If SPI.begin() fails attach, SD.begin() still
    // returns true on the half-started bus and talks to the wrong pins.
    // GPIO1 is SCK — release UART0 from it (C5 UART0 lives on 11/12).
    delay(500);
    pinMode(SD_MISO, INPUT_PULLUP);
    digitalWrite(SD_CS, HIGH);
#if defined(CONFIG_IDF_TARGET_ESP32C5)
    uart_set_pin(UART_NUM_0, 11, 12, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
#endif
    bool spiOk = SPI.begin(SD_SCK, SD_MISO, SD_MOSI, -1);
    Serial.print("  SPI.begin SCK=");
    Serial.print(SD_SCK);
    Serial.print(" MISO=");
    Serial.print(SD_MISO);
    Serial.print(" MOSI=");
    Serial.print(SD_MOSI);
    Serial.print(" -> ");
    Serial.println(spiOk ? "OK" : "FAIL (pin attach)");
    if (!spiOk) {
        SPI.end();
        delay(100);
        spiOk = SPI.begin(SD_SCK, SD_MISO, SD_MOSI, -1);
        Serial.print("  SPI.begin retry -> ");
        Serial.println(spiOk ? "OK" : "FAIL");
    }
    delay(300);
    
    uint32_t speeds[] = {4000000, 1000000, 400000};
    const char* speedNames[] = {"4MHz", "1MHz", "400kHz"};
    
    for (int round = 0; round < 4 && !sdInitOk; round++) {
        if (round > 0) {
            Serial.print("  Retry round ");
            Serial.println(round + 1);
            SD.end();
            delay(200);
            digitalWrite(SD_CS, HIGH);
        }
        for (int i = 0; i < 3 && !sdInitOk; i++) {
            Serial.print("  Trying ");
            Serial.print(speedNames[i]);
            Serial.print("... ");
            
            if (SD.begin(SD_CS, SPI, speeds[i])) {
                Serial.println("SUCCESS!");
                sdInitOk = true;
            } else {
                Serial.println("failed");
                SD.end();
                delay(150);
            }
        }
    }
    
    if (!sdInitOk) {
        Serial.println("  === SD INIT FAILED ===");
        Serial.print("  Check wiring: CS=GPIO");
        Serial.print(SD_CS);
        Serial.print(", SCK=GPIO");
        Serial.print(SD_SCK);
        Serial.print(", MOSI=GPIO");
        Serial.print(SD_MOSI);
        Serial.print(", MISO=GPIO");
        Serial.println(SD_MISO);
        Serial.println("  Verify: GND->GND, VCC->3.3V or 5V, card inserted, FAT32 format");
    }
    
    if (sdInitOk) {
        sdReady = true;
        Serial.println("=== SD CARD READY ===");
        
        // Show card info
        uint8_t cardType = SD.cardType();
        Serial.print("  Card type: ");
        if (cardType == CARD_NONE) {
            Serial.println("NONE (no card?)");
            sdReady = false;
        } else if (cardType == CARD_MMC) {
            Serial.println("MMC");
        } else if (cardType == CARD_SD) {
            Serial.println("SD");
        } else if (cardType == CARD_SDHC) {
            Serial.println("SDHC");
        } else {
            Serial.println("UNKNOWN");
        }
        
        if (sdReady) {
            uint64_t cardSize = SD.cardSize() / (1024 * 1024);
            Serial.print("  Card size: ");
            Serial.print((unsigned long)cardSize);
            Serial.println(" MB");
        }
        delay(50);  // Small delay before file operations
        
        // List root directory to verify SD card access
        File root = SD.open("/");
        if (root) {
            Serial.println("SD card root directory contents:");
            File file = root.openNextFile();
            int fileCount = 0;
            while (file) {
                Serial.print("  ");
                Serial.print(file.name());
                if (!file.isDirectory()) {
                    Serial.print(" (");
                    Serial.print(file.size());
                    Serial.println(" bytes)");
                } else {
                    Serial.println(" (DIR)");
                }
                file.close();
                file = root.openNextFile();
                fileCount++;
                if (fileCount > 20) break;  // Limit output
            }
            root.close();
            Serial.println("End of directory listing");
        } else {
            Serial.println("WARNING: Could not open SD root directory");
        }
        
        cleanupTempFiles();  // Remove orphaned temp files first
        delay(50);
        loadLists();  // Load whitelist and routers first
        loadWatchList();
        delay(50);
        loadSdOuiOverrides();  // Small SD OUI file → RAM (before SoftAP clients)
        delay(20);
        loadWindow3Config();
        // loadHotspotConfig(); // SoftAP mode — not required
        
        gpsSource = GPS_SOURCE_DEVICE;
        gpsSourceLocked = false;  // unlocked until NVS/SD says otherwise
        Serial.println("[GPS] Boot default before NVS/SD: Device (0), unlocked");
        loadGpsSourceConfig();  // SD/NVS may override
        loadGpsLockConfig();
        Serial.print("[GPS] Active after load: source=");
        Serial.print((int)gpsSource);
        if (gpsSource == GPS_SOURCE_DEVICE) Serial.print(" Device");
        else if (gpsSource == GPS_SOURCE_PHONE) Serial.print(" Phone");
        else Serial.print(" Both");
        Serial.print(", lock=");
        Serial.println(gpsSourceLocked ? "Locked" : "Unlocked");
        loadFilterConfig();  // Load filter state from internal NVS memory
        
        loadAllFindings();  // Then load all previous findings
        loadAlertStatesFromSd();  // alarm levels back from the card (only ALERT>0 rows)
        
        // Clean entries older than 7 days on startup
        cleanOldCacheEntries();
        lastCacheCleanup = millis();  // Reset timer after startup cleanup
        
        Serial.println("SD card data loading completed");
        saveWhitelistToNVS();
        persistBootDiagToSd();
    } else {
        Serial.println("ERROR: SD card initialization failed!");
        Serial.println("Check SD card connections and card format (must be FAT16/FAT32)");
        sdReady = false;
        sdBootFailed = true;
        loadWhitelistFromNVS();
        gpsSource = GPS_SOURCE_DEVICE;
        gpsSourceLocked = false;
        Serial.println("[GPS] Boot default before NVS (no SD): Device (0), unlocked");
        loadGpsSourceConfig();
        loadGpsLockConfig();
        Serial.print("[GPS] Active after load: source=");
        Serial.print((int)gpsSource);
        if (gpsSource == GPS_SOURCE_DEVICE) Serial.print(" Device");
        else if (gpsSource == GPS_SOURCE_PHONE) Serial.print(" Phone");
        else Serial.print(" Both");
        Serial.print(", lock=");
        Serial.println(gpsSourceLocked ? "Locked" : "Unlocked");
        loadFilterConfig();
    }

    loadAlertsFromNVS();  // NVS backup completes the card levels (works without a card too)

#if AFOSCA_DISPLAY_ENABLE
    displayInit();
#endif

    // SoftAP — AP_STA so scan + SoftAP can coexist; STA stays unconnected
    WiFi.mode(WIFI_AP_STA);
    #if ESP_IDF_VERSION_MAJOR >= 5 && defined(CONFIG_IDF_TARGET_ESP32C5)
    esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
    Serial.println("[WiFi] Band AUTO (2.4+5 GHz listen). SoftAP stays ch6.");
    #endif
    IPAddress apIP(192, 168, 4, 1);
    IPAddress apGW(192, 168, 4, 1);
    IPAddress apMask(255, 255, 255, 0);
    WiFi.softAPConfig(apIP, apGW, apMask);
    // SoftAP must stay awake — C5 PS sleep drops TCP after phone screen/background.
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    bool apOk = WiFi.softAP(AFOSCA_AP_SSID, AFOSCA_AP_PASS, AFOSCA_AP_CHANNEL, 0, 4);
    esp_wifi_set_channel(AFOSCA_AP_CHANNEL, WIFI_SECOND_CHAN_NONE);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_ps(WIFI_PS_NONE);
    delay(300);
    Serial.println();
    Serial.println("========================================");
    if (apOk) {
        Serial.println("[WiFi] SoftAP STARTED (ch6, WPA2)");
        Serial.print("[WiFi] SSID: ");
        Serial.println(AFOSCA_AP_SSID);
        Serial.print("[WiFi] PASS: ");
        Serial.println(AFOSCA_AP_PASS);
        Serial.print("[WiFi] Open: http://");
        Serial.println(WiFi.softAPIP());
        Serial.println("[WiFi] SoftAP: keep AP up with client; idle=scan burst+ch6 dwell (join anytime)");
    } else {
        Serial.println("[WiFi] ERROR: SoftAP failed!");
    }
    Serial.println("========================================");
    Serial.println();
    setRgbLed(0, 0, 0);  // LED off (no status blink)

    // No NTP in SoftAP-only (set time from phone UI)
    Serial.println("[TIME] Clock comes from GPS RMC/GGA. Phone timestamp is ignored.");
    
    gpsCurrentBaud = GPS_BAUD;
    gpsBaudIndex = 0;
    gpsBaudChangePending = false;
    gpsBaudHuntRound = 0;
    gpsModuleDetected = false;
    gpsBaudConfirmed = false;
#if AFOSCA_GPS_AUTO_BAUD
    gpsAutoBaudDone = false;
    loadGpsBaudConfig();  // may override gpsCurrentBaud
#else
    gpsAutoBaudDone = true;   // no hunt
    gpsBaudLoadedFromNvs = false;
#endif
    Serial1.setRxBufferSize(1024);  // SoftAP can starve loop; avoid UART overflow → false checksum fails
    Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    gpsCurrentBaud = GPS_BAUD;
    gpsMarkBaudWindowStart();
    gpsSerialStartTime = millis();
    gpsLastDiagCheck = 0;
    Serial.println("=== GPS MODULE INITIALIZATION ===");
    Serial.println("  Module: M100-5883 / AT5883-class (listen-only, GPS RX not connected)");
    Serial.print("  UART1 pins: RX=GPIO");
    Serial.print(GPS_RX_PIN);
    Serial.print(" (← GPS TX), TX=GPIO");
    Serial.print(GPS_TX_PIN);
    Serial.println(" unused");
    Serial.print("  Baud rate: ");
    Serial.print(GPS_BAUD);
#if AFOSCA_GPS_AUTO_BAUD
    Serial.println(" (auto-baud hunt enabled)");
#else
    Serial.println(" fixed (AFOSCA_GPS_AUTO_BAUD=0)");
#endif
    Serial.println("  Clock from RMC/GGA. Cold start: open sky; UI may show acq until fix.");

    // Setup web server routes
    server.on("/", handleRoot);
    server.on("/get_data", handleGetData);
    server.on("/router_page", handleRoot);
    server.on("/whitelist_page", handleRoot);
    server.on("/randomized_page", handleRoot);
    server.on("/ble_page", handleRoot);
    server.on("/toggle_filter", handleToggleFilter);
    server.on("/set_time", handleSetTime);
    server.on("/set_window3", handleSetWindow3);  // V2.4.5: TIME_WINDOW_3_MS setting
    server.on("/update_location", handleUpdateLocation);  // V2.MAP1: Update location from phone
    server.on("/safe_shutdown", HTTP_POST, handleSafeShutdown);  // Safe shutdown request
    server.on("/set_gps_source", handleSetGpsSource);  // V2.MAP1: Set GPS source
    server.on("/set_gps_lock", handleSetGpsLock);  // V2.MAP1: Toggle GPS lock
    // GET+query is reliable on SoftAP; POST body often arrives empty on ESP32 WebServer.
    server.on("/add_multi_white", HTTP_GET, handleAddWhite);
    server.on("/add_multi_white", HTTP_POST, handleAddWhite);
    server.on("/add_multi_router", HTTP_GET, handleAddRouter);
    server.on("/add_multi_router", HTTP_POST, handleAddRouter);
    server.on("/rem_white", HTTP_GET, handleRemWhite);
    server.on("/rem_white", HTTP_POST, handleRemWhite);
    server.on("/rem_router", HTTP_GET, handleRemRouter);
    server.on("/rem_router", HTTP_POST, handleRemRouter);
    server.on("/ip", handleGetIp);  // Return ESP32 IP address as JSON
    server.on("/device_map", handleDeviceMap);  // V2.MAP5: Self-contained offline map
    server.on("/AFOSCA_report.html", handleSdReportFile);
    server.on("/AFOSCA_maps.txt", handleSdMapsFile);
    server.on("/AFOSCA_track.kml", handleSdKmlFile);
    
    server.begin();
    Serial.println("Web server started");

#if AFOSCA_BAT_ADC_ENABLE && AFOSCA_BAT_ADC_EN_ENABLE
    pinMode(BAT_ADC_EN_PIN, OUTPUT);
    digitalWrite(BAT_ADC_EN_PIN, LOW);
#endif
    batPercent = -1;
#if !AFOSCA_BAT_ADC_ENABLE
    Serial.println("[BAT] disabled (set AFOSCA_BAT_ADC_ENABLE+BAT_ADC_PIN for WROOM-1 VBAT ADC)");
#else
    Serial.print("[BAT] ADC enabled on GPIO");
    Serial.println(BAT_ADC_PIN);
#endif
    
    // Initialize BLE
    // NOTE: DON'T start scanning here! WiFi connection is still establishing
    // and BLE scanning fails silently on ESP32-C5.
    // First scan is started in loop() after WiFi settles.
    Serial.println("Initializing BLE...");
    NimBLEDevice::init("AFOSCA");
    
    // Verify BLE initialized
    Serial.print("BLE Address: ");
    Serial.println(NimBLEDevice::getAddress().toString().c_str());
    
    NimBLEScan* pBLEScan = NimBLEDevice::getScan();
    pBLEScan->setScanCallbacks(&myScanCallbacks, false);
    // Passive: active scan + full window takes the same radio SoftAP beacons on.
    pBLEScan->setActiveScan(false);
    pBLEScan->setInterval(160);
    pBLEScan->setWindow(48);  // lower duty than 80 — SoftAP needs airtime
    pBLEScan->setMaxResults(0);
    pBLEScan->setDuplicateFilter(true);
    
    // IMPORTANT: Ensure bleScanInProgress is false so loop() can start scanning
    bleScanInProgress = false;
    
    Serial.println("BLE initialized - first scan will start in loop() after WiFi settles");
    Serial.print("[MEM] boot heap=");
    Serial.print(ESP.getFreeHeap());
    Serial.print(" maxBlock=");
    Serial.print(ESP.getMaxAllocHeap());
    Serial.print(" devices=");
    Serial.println(potentialFollowers.size());
    
#if AFOSCA_RGB_LED_ENABLE
    Serial.println("RGB LED GPIO 27 — boot blink done");
#endif
    Serial.println("[WiFi] Deauth feature removed (MAP6.1)");
    if (sdReady) {
        setRgbLed(0, 120, 0);
        delay(400);
        setRgbLed(0, 0, 0);
    }
    // No Serial with GPS+battery: orange flash = previous death was brownout/panic/WDT.
    if (strcmp(bootResetReason, "BROWNOUT") == 0 || strcmp(bootResetReason, "PANIC") == 0 ||
        strcmp(bootResetReason, "TASK_WDT") == 0 || strcmp(bootResetReason, "WDT") == 0) {
        for (int i = 0; i < 3; i++) {
            setRgbLed(255, 80, 0);
            delay(200);
            setRgbLed(0, 0, 0);
            delay(200);
        }
    }
}

void loop() {
    static unsigned long lastIpPrint = 0;
    unsigned long nowAp = millis();
    if (lastIpPrint == 0 || (nowAp - lastIpPrint > 120000)) {
        lastIpPrint = nowAp;
        Serial.print("[WiFi] SoftAP ");
        Serial.print(AFOSCA_AP_SSID);
        Serial.print(" | http://");
        Serial.print(WiFi.softAPIP());
        Serial.print(" | clients=");
        Serial.println(WiFi.softAPgetStationNum());
    }

    // SoftAP TCP first — pages and +WHITE die if scanDelete/Serial run before handleClient.
    server.handleClient();
    server.handleClient();
    server.handleClient();
    server.handleClient();
    const bool joinQuiet = inJoinQuiet();
    serviceAlertFx();   // walk feedback even while a phone is connected (no delay / radio)
#if AFOSCA_DISPLAY_ENABLE
    displayService();   // once a second, only changed rows; no radio
#endif
    const bool apHasClient = (WiFi.softAPgetStationNum() > 0);
    // Battery ADC only outside client + post-drop hold (rejoin window)
    if (!apHasClient && !joinQuiet) updateBatteryLevel();
    static bool radioClearedForClient = false;

    // Phone associated: SoftAP MUST stay up on ch6 — no hop/BLE/SD/NVS/baud.
    if (apHasClient) {
        if (wifiScanPending || bleScanInProgress) {
            if (wifiScanPending) {
                WiFi.scanDelete();
                wifiScanPending = false;
                wifiScanStartedMs = 0;
            }
            if (bleScanInProgress) {
                NimBLEScan* pHold = NimBLEDevice::getScan();
                if (pHold) pHold->stop();
                bleScanInProgress = false;
            }
            esp_wifi_set_channel(AFOSCA_AP_CHANNEL, WIFI_SECOND_CHAN_NONE);
            radioCooldownUntil = millis() + RADIO_COOLDOWN_MS;
        }
        if (!radioClearedForClient) {
            radioClearedForClient = true;
            esp_wifi_set_channel(AFOSCA_AP_CHANNEL, WIFI_SECOND_CHAN_NONE);
            WiFi.setSleep(false);
            esp_wifi_set_ps(WIFI_PS_NONE);
            softApBeaconDwellUntil = millis() + SOFTAP_BEACON_DWELL_MS;  // no set_channel spam
        }
        drainBleQueue();
        // GPS encode only (throttled) — no NVS/SD/baud (serviceGpsUart softApClient return).
        static uint8_t gpsUiDiv = 0;
        if ((++gpsUiDiv & 3) == 0) serviceGpsUart(24, false);
        for (int i = 0; i < 10; i++) { server.handleClient(); serviceAlertFx(); }
        if (safeShutdownRequested && !sdBusy && !safeShutdownReady) {
            safeShutdownReady = true;
            setRgbLed(0, 255, 0);
        }
        return;  // SoftAP+TCP only while linked
    }
    if (radioClearedForClient) {
        // SoftAP UI just ended — Serial showed heap≈14k / minFree≈312 after leave.
        radioClearedForClient = false;
        clearGetDataCache = true;
        softApHeapRecoverUntil = millis() + 20000UL;
        enforceDeviceLimit();
        Serial.print("[MEM] SoftAP leave recover heap=");
        Serial.print(ESP.getFreeHeap());
        Serial.print(" minFree=");
        Serial.println(ESP.getMinFreeHeap());
    }

    // Post-drop / listen-on-ch6: SoftAP must stay joinable — no hop/BLE/SD.
    // set_channel only once when entering quiet (spam every loop broke C5 rejoin).
    static bool joinQuietArmed = false;
    if (joinQuiet) {
        if (!joinQuietArmed) {
            joinQuietArmed = true;
            if (wifiScanPending) {
                WiFi.scanDelete();
                wifiScanPending = false;
                wifiScanStartedMs = 0;
            }
            if (bleScanInProgress) {
                NimBLEScan* pHold = NimBLEDevice::getScan();
                if (pHold) pHold->stop();
                bleScanInProgress = false;
            }
            esp_wifi_set_channel(AFOSCA_AP_CHANNEL, WIFI_SECOND_CHAN_NONE);
            WiFi.setSleep(false);
            esp_wifi_set_ps(WIFI_PS_NONE);
            radioCooldownUntil = millis() + RADIO_COOLDOWN_MS;
            Serial.println("[WiFi] SoftAP listen/rejoin — hold ch6");
        }
        drainBleQueue();
        serviceGpsUart(48, false);
        for (int i = 0; i < 8; i++) server.handleClient();
        return;
    }
    joinQuietArmed = false;

    processBleQueue();
    if (bleScanEndPending) {
        bleScanEndPending = false;
        Serial.print("[BLE] Scan complete. Reason: ");
        Serial.print(bleLastScanReason);
        Serial.print(", Devices found: ");
        Serial.println(bleLastScanCount);
        softApArmBeaconDwell();
        radioCooldownUntil = millis() + RADIO_COOLDOWN_MS;
    }

    // Trip SD flush: only well after rejoin window (hold + ≥1 listen). Hop+SD killed SoftAP.
    if (needsTripReport && softApHeavyIoOk() && !joinQuiet && !wifiScanPending &&
        apHoldCh6Until != 0 && safeTimeDiff(millis(), apHoldCh6Until) > 20000UL) {
        needsTripReport = false;
        forceFindingsReport = true;
        needsSaveFindings = true;  // rate-limited saveAllFindings — do not inline here
        // Report refreshed past the 10 min throttle: the phone reads it again right after joining.
        needsEventPage = true;
        needsKmlFile = true;
        eventPageNotBefore = millis() + 5000UL;
    }

    // Safe shutdown state check - update ready status and LED
    if (safeShutdownRequested && !sdBusy && !safeShutdownReady) {
        safeShutdownReady = true;
        Serial.println("[SHUTDOWN] Safe to power off - all SD operations complete");
        setRgbLed(0, 255, 0);  // Green LED = safe to power off
    }

    // Heartbeat NVS — rare; flash during hop made SoftAP vanish outdoors.
    static unsigned long lastAliveNv = 0;
    if (softApHeavyIoOk() && !joinQuiet && !wifiScanPending && !bleScanInProgress &&
        safeTimeDiff(millis(), lastAliveNv) > 180000UL) {
        lastAliveNv = millis();
        preferences.begin("afosca", false);
        preferences.putUInt("alive_s", (uint32_t)(millis() / 1000UL));
        preferences.end();
    }

    // Periodic memory check (every ~60 seconds)
    static unsigned long lastMemoryCheck = 0;
    unsigned long now = millis();
    if (now - lastMemoryCheck > 60000) {
        lastMemoryCheck = now;
        uint32_t freeHeap = ESP.getFreeHeap();
        Serial.print("[MEM] heap=");
        Serial.print(freeHeap);
        Serial.print(" devices=");
        Serial.print(potentialFollowers.size());
        Serial.print(" minFree=");
        Serial.print(ESP.getMinFreeHeap());
        Serial.print(" maxBlock=");
        Serial.print(ESP.getMaxAllocHeap());
        Serial.print(" clients=");
        Serial.println(WiFi.softAPgetStationNum());

        if (freeHeap < 20000) {
            Serial.println("[MEM] WARNING: Low memory — enforceDeviceLimit");
            enforceDeviceLimit();
            if (freeHeap < 15000) {
                String temp = "";
                temp.reserve(0);
            }
        }
    }

    // RAM cap: check every 5 s (saves to SD first, then evicts oldest non-alert devices)
    static unsigned long lastRamCapCheck = 0;
    if (safeTimeDiff(millis(), lastRamCapCheck) > 5000) {
        lastRamCapCheck = millis();
        if ((int)potentialFollowers.size() > MAX_DEVICES_IN_RAM && !httpClientBusy()) {
            enforceDeviceLimit();
        }
    }

    // Clean old cache entries every 7 days (never during UI priority)
    if (!httpPriorityActive() && millis() - lastCacheCleanup > CACHE_CLEANUP_INTERVAL) {
        lastCacheCleanup = millis();
        cleanOldCacheEntries();
    }

    // Time windows / scores — skip while phone is navigating UI
    if (!httpPriorityActive() && millis() - lastWindowUpdate > WINDOW_UPDATE_INTERVAL) {
        lastWindowUpdate = millis();
        updateTimeWindows();
        updateAllPersistenceScores();
    }
    
    // Watchdog: Release stuck sdBusy lock (if stuck for more than 30 seconds)
    // 30s is well above worst-case SD ops (10s timeout) to avoid interrupting legitimate operations
    if (sdBusy && safeTimeDiff(millis(), sdBusyStartTime) > 30000) {
        Serial.println("[SD] WARNING: sdBusy stuck for 30+ seconds - force releasing lock");
        sdBusy = false;
        sdFailCount++;
        if (sdFailCount >= SD_FAIL_THRESHOLD) {
            Serial.println("[SD] Too many timeouts - marking SD as not ready for reinit");
            sdReady = false;
            sdFailCount = 0;
        }
    }
    
    // One delayed SD.begin after boot fail only. A later sdReady=false must not
    // SD.end() a card that already mounted (that turned the UI from green to red).
    if (sdBootFailed && !sdReady && !sdRemountTried && millis() > 8000 &&
        !httpClientBusy() && !wifiScanPending && !bleScanInProgress && !sdBusy) {
        sdRemountTried = true;
        Serial.println("[SD] One-shot remount (no SPI.end)...");
        digitalWrite(SD_CS, HIGH);
        bool reinitOk = false;
        if (SD.begin(SD_CS, SPI, 400000)) {
            uint8_t t = SD.cardType();
            reinitOk = (t != CARD_NONE);
            if (!reinitOk) SD.end();
        }
        if (reinitOk) {
            Serial.println("[SD] Reinitialized successfully!");
            sdReady = true;
            sdBusy = false;
            sdFailCount = 0;
            // SoftAP already up — loader skips if a phone is joined
            loadSdOuiOverrides();
        } else {
            Serial.println("[SD] One-shot remount failed — SD off until reboot");
            setRgbLed(255, 0, 0);
            Serial.println("[SD] LED red — SD failed boot and one-shot");
        }
    }

    // SD health check. Do NOT SPI.end() after SoftAP is up (kills AP and the SPI pins).
    // Do NOT mark sdReady=false from a single open("/") — that was a false alarm that then
    // ran SPI.end() and made the card unrecoverable until reboot.
    if (softApHeavyIoOk() && !wifiScanPending && !bleScanInProgress &&
        millis() - lastSdCheck > SD_CHECK_INTERVAL) {
        lastSdCheck = millis();
        
        if (sdReady && !sdBusy) {
            uint8_t t = SD.cardType();
            if (t == CARD_NONE) {
                Serial.println("[SD] Health: cardType=NONE ignored (card stays mounted)");
            }
        }
    }
    
    // GPS when idle SoftAP — baud hunt OK; keep byte budget modest for heap/WDT.
    serviceGpsUart(128, true);
    
    // Filter/whitelist/GPS-baud NVS+SD only after SoftAP client gone + 15s cool-down.
    if (needsSaveGpsBaud && softApHeavyIoOk() && !joinQuiet) {
        flushGpsBaudConfigIfDue();
    }
    if (needsSaveFilterNvs && softApHeavyIoOk() && !joinQuiet) {
        needsSaveFilterNvs = false;
        saveFilterConfig();
    }
    if (needsSaveWhitelistNvs && softApHeavyIoOk() && !joinQuiet) {
        needsSaveWhitelistNvs = false;
        saveWhitelistToNVS();
    }
    // NVS alarm backup rarely (flash wear): at most every 5 min.
    static unsigned long lastAlertNvsMs = 0;
    if (needsSaveAlertNvs && softApHeavyIoOk() && !joinQuiet &&
        (lastAlertNvsMs == 0 || safeTimeDiff(millis(), lastAlertNvsMs) > 300000UL)) {
        lastAlertNvsMs = millis();
        needsSaveAlertNvs = false;
        saveAlertsToNVS();
    }

    if (sdReady) {
        #if ENABLE_MACVENDORS_API
        processMacVendorsApiQueue();
        #endif
        (void)needsReloadFindings;
    if (!sdBusy && softApLogIoOk() && !joinQuiet) {
            if (needsSaveWhitelist) {
                needsSaveWhitelist = false;
                saveList("/whitelist.txt", whitelist);
            }
            if (needsSaveRouters) {
                needsSaveRouters = false;
                saveList("/routers.txt", knownRouters);
            }
            // The alarm log and the watch list are small append/rewrite writes: priority over the heavy
            // findings save, so an alarm is on the card before the power is cut.
            if (needsFlushAlertLog) {
                flushAlertLog();
            }
            if (needsSaveWatchList) {
                saveWatchList();
            }
            static unsigned long lastFlagSave = 0;
            // Report only with headroom. SoftAP page left minFree≈500 in Serial.
            if (needsEventPage && !wifiScanPending && !bleScanInProgress &&
                millis() >= eventPageNotBefore &&
                ESP.getFreeHeap() > 36000UL && ESP.getMaxAllocHeap() > 10000UL) {
                needsEventPage = false;
                writeEventPage();
            }
            // KML in its own window after the report - two 1.2 s jobs must not share one tick.
            else if (needsKmlFile && !wifiScanPending && !bleScanInProgress &&
                     millis() >= eventPageNotBefore &&
                     ESP.getFreeHeap() > 36000UL && ESP.getMaxAllocHeap() > 10000UL) {
                needsKmlFile = false;
                writeKmlFile();
            }
            if (needsSaveFindings && !wifiScanPending &&
                safeTimeDiff(millis(), lastFlagSave) > 30000) {
                lastFlagSave = millis();
                needsSaveFindings = false;
                saveAllFindings();
            }
        }
    }
    
    server.handleClient();  // service UI between heavy tasks

    // WiFi scan ASYNC — SoftAP stays on ch6. All-ch scan moves the radio and blocks phone join.
    static unsigned long lastWiFiScan = 0;
    static unsigned long lastAllChScan = 0;
    static unsigned int wifiScanFailCount = 0;
    static unsigned long lastScanFailLog = 0;
    static bool lastScanWasAllCh = false;
    static unsigned long bleScanStartedMs = 0;
    const unsigned long SCAN_FAIL_LOG_INTERVAL = 300000;
    // Do NOT pause WiFi/BLE because SoftAP HTTP client exists (SPA /get_data).
    // httpClientBusy() stays true during most SoftAP UI time and starved the radio
    // → only a single early BLE ("Device Info") remained visible with ALL filter.
    const bool radioBlocked = false;
    const bool radioCooling = (millis() < radioCooldownUntil);
    // apHasClient already set at top of loop (early-return path when phone on AP)
    // ALL 13 channels: one 1-channel hop per cycle (<=300 ms off ch6), then ch6 restored.
    static const uint8_t WIFI_HOP_ORDER[] = {
        1, 6, 11, 2, 7, 12, 3, 8, 13, 4, 9, 5, 10
    };
    static const int WIFI_HOP_COUNT = (int)(sizeof(WIFI_HOP_ORDER) / sizeof(WIFI_HOP_ORDER[0]));
    static uint8_t wifiHopIdx = 0;
    static uint8_t lastScanCh = 0;
    // Between hops SoftAP dwells on ch6 (≥SOFTAP_BEACON_DWELL_MS via softApSuppressNewScan).
    const unsigned long WIFI_HOP_INTERVAL_MS = 2000;  // try next ch soon after dwell ends
    const unsigned long WIFI_HOP_CLIENT_MS = 10000;
    unsigned long scanInterval = apHasClient ? WIFI_HOP_CLIENT_MS : WIFI_HOP_INTERVAL_MS;
    if (joinQuiet) scanInterval = 8000;
    if (wifiScanFailCount >= 3) scanInterval = 60000;
    const bool wifiDue = !wifiScanPending &&
        safeTimeDiff(millis(), lastWiFiScan) > scanInterval;
    // BLE was starved: wifiDue stayed true whenever dwell ended, and BLE required !wifiDue.
    static unsigned long lastBLEScanGate = 0;
    static bool firstBLEScanStarted = false;
    const bool bleWant = !bleScanInProgress && !wifiScanPending &&
        (!firstBLEScanStarted || safeTimeDiff(millis(), lastBLEScanGate) > BLE_SCAN_INTERVAL);

    // Phone on AP or post-drop hold: no scan/BLE, force ch6. scanDelete during
    // association was killing SoftAP after the first successful join.
    if ((apHasClient || millis() < apHoldCh6Until) && (wifiScanPending || bleScanInProgress)) {
        if (wifiScanPending) {
            WiFi.scanDelete();
            wifiScanPending = false;
            wifiScanStartedMs = 0;
        }
        if (bleScanInProgress) {
            NimBLEScan* pHold = NimBLEDevice::getScan();
            if (pHold) pHold->stop();
            bleScanInProgress = false;
            bleScanStartedMs = 0;
        }
        esp_wifi_set_channel(AFOSCA_AP_CHANNEL, WIFI_SECOND_CHAN_NONE);
    }
    if (!apHasClient && joinQuiet && wifiScanPending && lastScanCh != AFOSCA_AP_CHANNEL) {
        WiFi.scanDelete();
        wifiScanPending = false;
        wifiScanStartedMs = 0;
        esp_wifi_set_channel(AFOSCA_AP_CHANNEL, WIFI_SECOND_CHAN_NONE);
        Serial.println("[WiFi] Join listen — back to ch6");
    }

    // SoftAP GET / can drop free heap into the low 20k / minFree~1k after heavy BLE.
    // WiFi hop is short — allow from 28k. BLE waits for SoftAP-leave recover window.
    const bool heapOkForWifi = (ESP.getFreeHeap() > 28000UL) &&
        (ESP.getMaxAllocHeap() > 6000UL);
    // getMinFreeHeap() is the all-time low since boot and never climbs back: it left
    // BLE permanently off after one tight HTTP moment. The gate now looks only at
    // the current situation.
    const bool heapOkForBle  = (millis() >= softApHeapRecoverUntil) &&
        (ESP.getFreeHeap() > 36000UL) && (ESP.getMaxAllocHeap() > 10000UL);
    // BLE used to take every free slot: its 3 s scan plus the 4 s dwell
    // ate the whole 8 s interval, so a WiFi hop never started.
    static bool wifiTurnNext = true;
    const bool radioFree = !apHasClient && !joinQuiet && !softApSuppressNewScan() &&
        !radioBlocked && !bleScanInProgress && !wifiScanPending && !radioCooling && heapOkForWifi;
    // The turn normally comes back when a BLE scan starts. If BLE is blocked by the heap,
    // the turn would otherwise never return and the WiFi hop would stall too.
    const bool startWifi = radioFree && wifiDue && (wifiTurnNext || !bleWant || !heapOkForBle);
    if (startWifi) {
        wifiTurnNext = false;
        lastWiFiScan = millis();
        uint8_t scanChannel = AFOSCA_AP_CHANNEL;
        if (!apHasClient && !joinQuiet) {
            scanChannel = WIFI_HOP_ORDER[wifiHopIdx % WIFI_HOP_COUNT];
            wifiHopIdx++;
        }
        lastScanCh = scanChannel;
        lastScanWasAllCh = (scanChannel != AFOSCA_AP_CHANNEL);
        (void)lastAllChScan;
        int result = WiFi.scanNetworks(true, true, false, 300, scanChannel);
        if (result == WIFI_SCAN_RUNNING) {
            wifiScanPending = true;
            wifiScanStartedMs = millis();
        } else if (result == WIFI_SCAN_FAILED) {
            wifiScanFailCount++;
            lastScanWasAllCh = false;
            softApArmBeaconDwell();
            if (safeTimeDiff(millis(), lastScanFailLog) >= SCAN_FAIL_LOG_INTERVAL) {
                lastScanFailLog = millis();
                Serial.println("[WiFi] Async scan start failed");
            }
        }
    }

    // Stuck WiFi scan — free radio (was 12s; 10s matches client-path timeout).
    if (wifiScanPending && wifiScanStartedMs != 0 &&
        safeTimeDiff(millis(), wifiScanStartedMs) > 10000UL) {
        Serial.println("[WiFi] Scan stuck — abort, SoftAP ch6 dwell");
        WiFi.scanDelete();
        wifiScanPending = false;
        wifiScanStartedMs = 0;
        softApArmBeaconDwell();
        radioCooldownUntil = millis() + RADIO_COOLDOWN_MS;
    }
    if (bleScanInProgress && bleScanStartedMs != 0 &&
        safeTimeDiff(millis(), bleScanStartedMs) > (BLE_SCAN_DURATION * 1000UL + 5000UL)) {
        Serial.println("[BLE] Scan stuck — stop, SoftAP ch6 dwell");
        NimBLEScan* pStuck = NimBLEDevice::getScan();
        if (pStuck) pStuck->stop();
        bleScanInProgress = false;
        bleScanStartedMs = 0;
        softApArmBeaconDwell();
    }

    if (wifiScanPending) {
        int n = WiFi.scanComplete();
        if (n >= 0) {
            wifiScanPending = false;
            wifiScanStartedMs = 0;
            if (n > 0) {
                wifiScanFailCount = 0;
                Serial.print("[WiFi] Scan found ");
                Serial.print(n);
                Serial.print(" networks (ch");
                Serial.print(lastScanCh);
                Serial.println(")");
                for (int i = 0; i < n; i++) {
                    processDevice("WiFi", WiFi.BSSIDstr(i), WiFi.RSSI(i), WiFi.SSID(i), WiFi.channel(i));
                    if ((i & 3) == 3) { yield(); server.handleClient(); }
                }
                needsSaveFindings = true;
            } else {
                wifiScanFailCount = 0;
                // An empty channel used to stay silent, which looked like WiFi was not
                // scanning at all. The hop list has plenty of channels with no access points.
                Serial.print("[WiFi] Scan found 0 networks (ch");
                Serial.print(lastScanCh);
                Serial.println(")");
            }
            WiFi.scanDelete();
            // SoftAP joinable anytime: restore ch6 + dwell (not 15s hop windows).
            softApArmBeaconDwell();
            lastScanWasAllCh = false;
            radioCooldownUntil = millis() + RADIO_COOLDOWN_MS;
        } else if (n == WIFI_SCAN_FAILED) {
            wifiScanPending = false;
            wifiScanStartedMs = 0;
            wifiScanFailCount++;
            WiFi.scanDelete();
            softApArmBeaconDwell();
            lastScanWasAllCh = false;
            radioCooldownUntil = millis() + RADIO_COOLDOWN_MS;
            if (safeTimeDiff(millis(), lastScanFailLog) >= SCAN_FAIL_LOG_INTERVAL) {
                lastScanFailLog = millis();
                Serial.println("[WiFi] Scan failed");
            }
        }
    }
    
    // BLE scan — WiFi hop yields (bleWant) so this actually runs. NimBLE duration is ms.
    static unsigned long setupCompleteTime = 0;
    const uint32_t bleDur = BLE_SCAN_DURATION * 1000UL;
    
    if (setupCompleteTime == 0) {
        setupCompleteTime = millis();
    }
    
    if (!startWifi && !apHasClient && !joinQuiet && !softApSuppressNewScan() && bleWant &&
        !radioBlocked && heapOkForBle && !wifiScanPending && !bleScanInProgress &&
        (millis() - setupCompleteTime > 2500) &&
        (millis() > radioCooldownUntil)) {
        wifiTurnNext = true;
        firstBLEScanStarted = true;
        lastBLEScanGate = millis();
        bleScanInProgress = true;
        bleScanStartedMs = millis();
        bleDevicesFoundThisScan = 0;
        Serial.println("[BLE] Starting scan (3s passive)...");
        NimBLEScan* pScan = NimBLEDevice::getScan();
        // SoftAP-safe: match init (passive + window 48). Active/window 80 starved AP airtime
        // and left heap near death for GET /. Do NOT reintroduce window 160.
        pScan->setActiveScan(false);
        pScan->setInterval(160);
        pScan->setWindow(48);
        pScan->clearResults();
        if (!pScan->start(bleDur, false)) {
            Serial.println("[BLE] ERROR: Failed to start scan!");
            bleScanInProgress = false;
            bleScanStartedMs = 0;
            // Leave the slot. A failed start must not keep bleWant true,
            // or WiFi hops never run.
            firstBLEScanStarted = true;
            lastBLEScanGate = millis();
            wifiTurnNext = true;
            softApArmBeaconDwell();
            radioCooldownUntil = millis() + RADIO_COOLDOWN_MS;
        }
    }
    
    // Findings → SD only when SoftAP idle (no client, not dwell, softApHeavyIoOk).
    static unsigned long lastSaveFindings = 0;
    if (needsSaveFindings && softApLogIoOk() && !joinQuiet && !wifiScanPending &&
        !bleScanInProgress && safeTimeDiff(millis(), lastSaveFindings) > 15000UL) {
        lastSaveFindings = millis();
        needsSaveFindings = false;
        saveAllFindings();
    } else if (sdReady && softApLogIoOk() && !joinQuiet && !wifiScanPending &&
               !bleScanInProgress &&
               safeTimeDiff(millis(), lastSaveFindings) > FINDINGS_SAVE_INTERVAL_MS) {
        lastSaveFindings = millis();
        needsSaveFindings = false;
        saveAllFindings();
    }
}
