# AFOSCA C6-LCD147

Pocket-sized follower detector for the Waveshare **ESP32-C6-Touch-LCD-1.47** board.
The device listens continuously to 2.4 GHz WiFi and BLE, locates every hit with a GPS module,
writes everything to the onboard SD card and shows status and alarms on its own display.
No phone is needed during the trip. You connect a phone only afterwards, to read the log.

Sketch: `AFOSCA_C6_LCD147_EN.ino` (the only `.ino` in this folder).

This is the English twin of `D:\CURSOR\AFOSCA_C6_LCD147`. The firmware is identical; only the
display texts, Serial messages and phone pages are in English. Both folders are built and
flashed the same way, and both write the same file formats to the card. Keep code changes in
one folder and port them to the other, so the two stay in step.

---

## 1. Hardware

| Part | What |
|---|---|
| Board | Waveshare ESP32-C6-Touch-LCD-1.47 (ESP32-C6FH8, 8 MB flash, no PSRAM) |
| Radios | 2.4 GHz WiFi 6 and Bluetooth 5 LE. **This board's C6 cannot hear 5 GHz** |
| Display | 1.47" IPS 172 × 320, JD9853 controller (SPI) |
| Touch | AXS5106L (I²C): 5 s hold wakes the screen, swipe browses pages |
| Storage | onboard microSD slot, FAT32 |
| Battery | single-cell 3.7 V LiPo, charger on board (ETA6098) |
| Motion | QMI8658 accelerometer: raise the device and tap three times to wake the screen |
| GPS | external module, M100-5883 / AT5883 class, NMEA at 115200 |

The board has no RGB LED and no vibration motor. While you walk, an alarm shows on the display.

---

## 2. Wiring

Everything is on the board except the GPS and the battery. Those go to the 22-pin header,
whose pin names are printed on the board.

### GPS: HGLRC M100-5883

u-blox M10, 3.3–5 V, about 40 mA, default 115200 baud, 10 Hz. Module pins: SCL, SDA, RX, TX, 5V, GND.

| M100-5883 | Board pin | Note |
|---|---|---|
| TX | **ESP_RXD (GPIO17)** | the ESP listens to this |
| RX | leave unconnected | GPIO16 (ESP_TXD) stays free; no commands are sent to the module |
| 5V | **3V3** | input of the module's own regulator, 3.3 V is enough |
| GND | **GND** | |
| SCL / SDA | leave unconnected | QMC5883 compass, unused |

Baud rate is fixed at 115200.

**Why 3V3 and not VBAT or VBUS.** The module's range is 3.3–5 V. 3V3 stays steady for the whole
battery life. VBAT drops below 3.3 V as the battery empties, which can make the GPS stutter.
VBUS is 0 V on battery. If the GPS does not work from 3V3, try VBAT with a full battery.

There is no V_BCKP pin, so after a long break the satellite search is a cold start
(about 30 s under open sky).

Point the GPS antenna at the sky and keep it away from the board's own antenna.

If the log shows `[GPS] diag ... chars=0`, no characters arrive from the GPS: check TX → ESP_RXD,
VCC and GND.

### Battery (single-cell LiPo, 3.7 V)

| Battery | Board pin |
|---|---|
| Plus (+) | **VBAT** |
| Minus (−) | **GND** |

- Charging happens automatically from USB-C (the board's ETA6098).
- Voltage measurement is already on the board (GPIO0, factor 3); nothing extra is wired.
- **Never connect the battery to 3V3 or VBUS.** Check polarity before connecting.
- Recommended: a slide switch in the battery plus lead, because the device never deep-sleeps.

### Onboard pins (already soldered, for reference)

| Function | GPIO |
|---|---|
| SD SCK / MOSI / MISO / CS | 1 / 2 / 3 / 4 |
| LCD SCK / MOSI (shared with SD) | 1 / 2 |
| LCD CS / DC / RST / backlight | 14 / 15 / 22 / 23 |
| Touch SDA / SCL / RST / INT | 18 / 19 / 20 / 21 |
| IMU QMI8658 SDA / SCL (same I²C as touch) | 18 / 19 |
| IMU QMI8658 INT1 / INT2 (unused) | 5 / 6 |
| Battery voltage (ADC, divider 200k/100k) | 0 |
| USB D− / D+ | 12 / 13 |
| GPS UART (UART0) TX / RX | 16 / 17 |
| BOOT button (wakes the display) | 9 |

SD and display share the same SPI bus. The sketch holds the display CS high from boot, so the
panel never answers card traffic.

### Free pins

| GPIO | State |
|---|---|
| **7** | **Free**, on the header, not connected to anything on the board. Reserved for a piezo. |
| 8 | On the header, but a boot strapping pin: if an external circuit pulls it low at boot, the device will not start or flashing is blocked. Spare only. |
| 5 / 6 | IMU interrupts. Unused: taps are read from the accelerometer over I²C. |

Everything else belongs to the display, SD, touch, USB, GPS or battery measurement.

### Piezo (planned, not coded yet)

A passive piezo is the recommendation: the code can play a different sound per level
(for example one beep at level 2 and three at level 3).

- **Quiet, direct:** GPIO7 → 100–220 Ω → piezo → GND. Tone by PWM at 2–4 kHz.
- **Louder, with a transistor:** GPIO7 → 1 kΩ → NPN base (BC337) or N-MOSFET gate (AO3400),
  100 kΩ from base/gate to GND (no sound at boot). Piezo from VBAT to the collector/drain.
  A magnetic (coil) buzzer also needs a flyback diode; a plain piezo does not.
- **Active buzzer** (its own tone, 20–30 mA): only through a transistor, never straight from a pin.

---

## 3. Battery

- **Cell:** single-cell 3.7 V LiPo or Li-ion, preferably with a protection circuit (PCM).
  Plus to VBAT, minus to GND. Check polarity before connecting.
- **Charging:** the ETA6098 charger charges whenever USB-C is connected. No code or settings
  needed. Charging stops on its own when the cell is full, so USB may stay plugged in.
- **Charge LED:** the board LED is lit while charging and goes out when the cell is full.
- **Charge on the display:** the sketch reads the battery voltage from GPIO0 (voltage × 3) every
  30 s and shows percent and volts. The scale is linear: 3.00 V = 0 % and 4.20 V = 100 %.
- **With USB connected:** the display sees the charging voltage (about 4.2 V), so the percentage
  reads full while charging. The real charge shows after USB is unplugged.
- **When it measures:** the battery is not measured while a phone is connected to the AP or has
  just left. The previous reading stays on the display then.
- **Empty battery:** below 3.30 V the device flushes its buffers to the card, stops writing and
  shows `Battery empty - charge`. This protects the trip's data from a brownout mid-write.

Limits at the top of the sketch:

```c
#define AFOSCA_BAT_ADC_ENABLE 1
#define BAT_ADC_PIN 0
#define BAT_DIVIDER_RATIO 3.0f   // VBAT = ADC_mV / 1000 * 3
#define BAT_V_EMPTY 3.00f
#define BAT_V_FULL  4.20f
#define BAT_CRITICAL_V 3.30f
```

**Runtime estimate** (calculated, not measured): WiFi and BLE scanning about 100–130 mA, GPS
about 25–30 mA and the dimmed display a few mA. Roughly 150 mA in total, so 1000 mAh ≈ 6 h and
2000 mAh ≈ 12 h. Full backlight adds about 20 mA.

---

## 4. Display

Portrait layout, large glyphs and only what matters. The screen is dark most of the time to
save the battery, and the panel keeps the last image while the backlight is off.

**Top bar**
- Satellite on the left: green = GPS fix now, red = no signal.
- Battery on the right: 5 bars, one bar = 20 %. Green above 50 %, yellow above 20 %, otherwise red.

**No current alarm:** a large green **OK** and `no followers`, or `N in memory` when the card
holds old alarms that have not been heard recently. Below that, the large **BLE** and **WiFi**
counters: how many devices were heard in the last two minutes.

**With a current alarm:**
- **ALARM** on red (level 3) or **CAUTION** (levels 1–2).
- Three coloured boxes with a count and the level name below: **Along** (1, yellow),
  **Again** (2, orange), **Follows** (3, red). A grey box means no devices at that level.
- One device at a time: name, full MAC, reason and how long ago it was heard.
- The bottom bar shows the page, for example `2 / 4   >`.

Alarms that exist only on the card are shown as **IN MEMORY** in grey, never as a big ALARM.
A device must have been heard within the last 5 minutes to raise the big state.

**Status page:** the last page lists SD state, battery volts and percent, satellite count and
uptime.

**Bottom bar messages:** `Battery empty - charge` (red), `SD ERROR` (red), `Safe to power off`
(green), `Phone connected` (blue). With nothing to report the bar is omitted and the BLE/WiFi
counters fill the lower half.

Your own (whitelisted) devices and routers are excluded from the counters and the alarms.

**Waking the display**
- After a reset the screen stays **dark**: there is no splash, and alarms restored from the card
  do not light it.
- **BOOT button** wakes it. While lit, a press steps to the next page.
- **Hold the device upright and tap the case three times** within about 1.2 s. Both are
  required: taps alone in a pocket do nothing, and raising alone does nothing.
- **The same upright pose plus three taps turns the screen off** while it is lit. After that a
  phone or the alarm blink will not relight it for 30 s (`DISPLAY_TAP_OFF_MS`); a new or risen
  alarm still does.
- Upright means at least 0.8 g of gravity on the device's long axis and at most 0.5 g on the
  display normal (`IMU_RAISE_UP_MG` and `IMU_RAISE_FLAT_MG`). A tilted device or one lying on a
  table does not qualify, and the pose must have been read at most 4 s before the taps.
- **Hold a finger on the glass for over 5 seconds.** A short touch while dark does nothing.
- While lit, **swipe left to right** for the next page and right to left for the previous one.
- A new or risen alarm wakes the screen by itself. Level 3 keeps it on for a minute.
- While a phone is connected, the screen stays on.
- The backlight goes out 30 s after the last wake.

Settings at the top of the sketch:

```c
#define AFOSCA_DISPLAY_ENABLE 1
#define DISPLAY_ROTATION 0            // 2 = rotate 180° (USB at the other end)
#define DISPLAY_BL_ON 170             // brightness 0..255
#define DISPLAY_BL_DIM 0              // 0 = backlight off
#define DISPLAY_DIM_AFTER_MS 30000UL  // backlight off after this
#define DISPLAY_DARK_ON_BOOT 1        // 1 = dark after reset, no splash
#define DISPLAY_WAKE_BTN_PIN 9        // BOOT button
#define IMU_RAISE_WINDOW_MS 15000     // how long a raise accepts taps
#define DISPLAY_TAP_OFF_MS 30000UL    // after a manual off, ignore phone/alarm relight this long
#define TOUCH_HOLD_MS 5000            // hold that wakes the screen
#define TOUCH_SWIPE_FORWARD -1        // flip the sign if swipes browse the wrong way
```

The display never touches the radio or the SoftAP. It skips its turn whenever the SD card is busy.

---

## 5. Use

1. Wire the GPS and the battery (section 2). Insert a FAT32-formatted microSD card.
2. Power up outdoors. Wait until the satellite icon turns green. A cold start can take minutes.
3. Walk the trip **with no phone connected**. The device scans, locates and writes to the card
   on its own.
4. If a level rises to three, the display turns red and lights up by itself.
5. Afterwards join the WiFi network **`AFOSCA`** (password **`afosca1234`**) and open
   **`http://192.168.4.1`**.
6. For a fresh report: join once, disconnect, wait about 30 s and join again. The report is
   written only while no phone is connected.
7. Maps are best viewed on a computer: take the card and open `AFOSCA_report.html` or
   `AFOSCA_track.kml`.
8. Power off only when the bottom bar shows `Safe to power off` (requested from the phone UI),
   or when no phone is connected and the card is not being written.

Turn the phone's VPN off when joining the AFOSCA network. The AP has no internet, so a Google
Maps link opens only after you leave the AP.

---

## 6. Alarm logic

Close means **−70 dBm** on WiFi (about 15 m) and **−80 dBm** on BLE (about 10 m). A weaker hit
is logged but does not raise an alarm.

| Level | Name | Condition |
|---|---|---|
| 1 | along (yellow) | two close periods with movement in between |
| 2 | again (orange) | a watch-list device is close again, over 200 m from the old place |
| 3 | confirmed (red) | three close periods or three different places |

- A new period needs **150 m** of movement. A separate encounter needs a **10 min** gap.
- A track point is stored about every **50 m**, at most **40 points** per device.
- A level never falls on its own. It survives a power cut on the card (`all_findings.txt`,
  `watch.txt`) and in NVS.
- Whitelisted devices never alarm. A whitelist hit also covers the same radio address that
  differs only in the locally administered bit (`38:…` / `3A:…`).

### Trackers

Tracker addresses rotate about every 15 minutes, so each type is collected as its own permanent
hit:

| Hit | Detection | What |
|---|---|---|
| `FINDMY-TRACKER` | Apple `4C 00 12` or service `FD44` | AirTag, Chipolo ONE Spot, Find My accessories |
| `TILE-TRACKER` | service `FEED` / `FEEC` | Tile |
| `SMARTTAG-TRACKER` | service `FD5A` / `FD59` | Samsung Galaxy SmartTag |
| `GOOGLE-TRACKER` | service `FE2C` without a Fast Pair model | Chipolo ONE Point, Pebblebee, Moto Tag |

**An iPhone is not an AirTag.** Current iOS advertises Find My from a powered-on phone as well.
Only an address that sends Find My only (type `0x12`) at least three times and never Nearby Info
(`0x10`) is treated as a tracker.

Your own tracker: add it to the whitelist from the phone UI. That also clears its stored level.

### Smart glasses and wearables

Meta Ray-Ban, Snap Spectacles, Xreal, Vuzix and others are recognised by name or OUI and marked
`[LASIT]`. The mark does not raise a level. Oura, Polar, Suunto, Garmin and others show up under
the manufacturer name.

**Coming, not coded yet:** the period and waypoint model (`V8_HÄLYTYS.txt` section 9, Finnish).

---

## 7. Files on the SD card

| File | Contents |
|---|---|
| `all_findings.txt` | every hit, CSV, 7 days: `TYPE,MAC,NAME,HIT_COUNT,ENC_COUNT,FIRST_SEEN,LAST_SEEN,ALERT,REASON,RSSI,LOC,ENCOUNTER_COORDS` |
| `alerts.txt` | alarm log, append only: `EPOCH,EVENT,TYPE,MAC,NAME,LEVEL,REASON,RSSI,LAT,LON` |
| `alerts_prev.txt` | previous alarm log, once `alerts.txt` passed 200 kB |
| `AFOSCA_report.html` | analysis page: times, latest place, Google Maps links |
| `AFOSCA_track.kml` | all tracks for Google Earth / My Maps |
| `AFOSCA_maps.txt` | raw Maps URLs |
| `watch.txt` | watch list: `id,lat,lon,level,epoch` |
| `whitelist.txt` | your own devices: `MAC,TYPE,NAME` |
| `routers.txt` | devices marked as routers |

Events in `alerts.txt`: `TASO` (level rose), `SIIRTO` (an alarming device moved along, at most
every 2 min) and `PALUU` (the same device was gone for at least 10 min and was heard again).
These event keywords are Finnish in both builds, so one card can be read by either version.

The reason words differ by build: this one writes `along`, `again`, `confirmed`, `place`,
`passerby` and `own`. It also reads the Finnish words written by the other build, so levels
survive when you move a card between the two.

The OUI files in the card's `sd_files/` folder (`oui_vendors.txt`, `oui_overrides.txt`) can be
copied to the card root to fill in manufacturer names.

---

## 8. Maps

- **Best:** drag `AFOSCA_track.kml` into Google Earth or import it into Google My Maps. Colours:
  red = level 3, orange = 1–2, blue = plain log.
- **Row by row:** open `AFOSCA_report.html` and click the map column. One point opens as a pin,
  several as a route (at most 8 points).
- **On a phone:** `http://192.168.4.1/AFOSCA_report.html` and `http://192.168.4.1/AFOSCA_track.kml`.
  Copy the link, leave the AP and paste it into a browser.

---

## 9. Building and flashing

You need Arduino ESP32 core 3.3.x and the libraries NimBLE-Arduino 2.5.2, TinyGPSPlus 1.0.3,
U8g2 and GFX_Library_for_Arduino 1.7.0. All of them live in `d:\Arduino\libraries`.

### Arduino IDE, Tools menu

| Setting | Value |
|---|---|
| Board | ESP32C6 Dev Module |
| Upload Speed | 921600 |
| **USB CDC On Boot** | **Enabled** (mandatory) |
| CPU Frequency | 160MHz (WiFi) |
| Flash Frequency | 80MHz |
| Flash Mode | QIO |
| **Flash Size** | **8MB (64Mb)** |
| **Partition Scheme** | **Huge APP (3MB No OTA/1MB SPIFFS)** |
| Core Debug Level | None |
| Erase All Flash Before Sketch Upload | Disabled |
| JTAG Adapter | Disabled |
| Zigbee Mode | Disabled |

USB CDC On Boot is mandatory because the GPS uses UART0 pins 16 and 17. Without it the build
stops at a deliberate error. The same happens for the wrong target chip.

### Command line

Replace `COM5` with the right port. This build uses its own build folder, so it does not
disturb the Finnish one.

```powershell
cd D:\CURSOR\AFOSCA_C6_LCD147_EN
arduino-cli compile --fqbn "esp32:esp32:esp32c6:CDCOnBoot=cdc,FlashSize=8M,PartitionScheme=huge_app" --libraries d:\Arduino\libraries --build-path d:\Arduino\_build_c6lcd147_en --warnings none .
arduino-cli upload -p COM5 --fqbn "esp32:esp32:esp32c6:CDCOnBoot=cdc,FlashSize=8M,PartitionScheme=huge_app" --input-dir d:\Arduino\_build_c6lcd147_en .
arduino-cli monitor -p COM5 -c baudrate=115200
```

A full build takes about 15 minutes the first time, because every library is compiled into the
new folder. Later builds compile only the sketch, roughly 5 minutes. Never kill a build in the
middle: the cache is lost and the next one starts from scratch.

If the first upload does not connect (the board ships with a demo): hold **BOOT**, press
**RESET**, then release BOOT. Upload again and press RESET afterwards.

Keep only one `.ino` in the sketch folder; backups belong in `backups/` with the suffix
`.ino.bak`.

---

## 10. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Build: `Set Tools > USB CDC On Boot = Enabled` | set USB CDC On Boot = Enabled |
| Build: `is for ESP32-C6` | the selected board is not ESP32C6 Dev Module |
| Serial Monitor empty | USB CDC On Boot off or wrong port; press RESET |
| Display black | the Serial log must show `[LCD] JD9853 172x320 OK`. After a reset the screen is dark on purpose: press BOOT |
| Image upside down | `DISPLAY_ROTATION 2` |
| Colours inverted (white shows black) | panel inversion; change `lcd->invertDisplay(true)` to `false` in `displayInit()` |
| `SD ERROR` | card must be FAT32 and fully inserted. Serial shows `SD ... SUCCESS!` or `SD INIT FAILED` |
| GPS never gets a fix | check GPS TX → ESP_RXD (GPIO17), supply, GND, antenna to the sky. `[GPS]` lines tell whether data arrives |
| Battery `?` on the status page | voltage below 2.5 V or above 4.6 V, or no battery connected |
| Battery 100 % all the time | USB is connected and the measurement sees the charging voltage |
| Taps do not wake | the device must be upright: `[RAISE]` must appear before `[TAP] wake` |
| Swipes browse the wrong way | set `TOUCH_SWIPE_FORWARD` to `1` |
| `[TOUCH] AXS5106L NOT RESPONDING` | touch chip did not answer on I²C; swipes then fall back to direction-less paging |

Important Serial lines:

```
[LCD] JD9853 172x320 OK                    display initialised
  Trying 4MHz... SUCCESS!                  SD card mounted
[IMU] QMI8658 0x6B rest x=.. y=.. z=..     accelerometer found
[TOUCH] AXS5106L 0x63 OK                   touch controller found
[BAT] ADC enabled on GPIO0                 battery measurement on
[WiFi] SoftAP STARTED (ch6, WPA2)          AP ready
[ALERT] Restored from SD: N alert row(s)   alarms restored
[ALERT] TASO,...                           new alarm
[ALERT] Wrote N event(s) to /alerts.txt    log written to the card
[RAISE] x=.. y=.. z=.. mg - now tap 3 times
[TAP] wake (raise + 3 taps)
[SWIPE] dx=.. dy=.. .. ms
```

---

## 11. Limits

- **This board's C6 radio cannot hear 5 GHz.** All 2.4 GHz devices and BLE (including trackers)
  are heard normally, but a device that lives only on 5 GHz never appears in the log at all — a
  missing hit is not a fault. The limit is in the silicon, not in the code: the same source
  builds for the C5, where `esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO)` and the UART0 remap
  already sit behind `CONFIG_IDF_TARGET_ESP32C5`. A C5 board would need its own pins, display
  driver, the `#error` guard at the top and a wider channel list (1–13 plus 36–165).
- No LED, no vibration and no deep sleep. An alarm shows only on the display until a piezo is wired.
- The touch menu is limited to waking and browsing. Trip start/stop from the screen is a plan,
  not code.
- No probe-request sniffing and no cellular. LoRa is a separate Heltec project.
- The SoftAP stays on channel 6. The join path is identical to MAP8 and is not touched without a
  separate request.
- The device never tries to identify people. Names and advertisement data are used only to keep
  one radio as one hit when its address rotates.
