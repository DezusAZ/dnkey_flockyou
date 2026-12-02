# dnkey_flockyou

ESP32-S3 firmware that watches Wi-Fi and BLE for Flock Safety and related surveillance-camera hardware. It signals a detection with the DNKey badge's NeoPixel "eyes" or with a buzzer on a Seeed Xiao ESP32-S3.

![C++](https://img.shields.io/badge/C%2B%2B-Arduino-00599C?logo=cplusplus&logoColor=white)
![MCU](https://img.shields.io/badge/MCU-ESP32--S3-E7352C?logo=espressif&logoColor=white)
![Build](https://img.shields.io/badge/Build-PlatformIO-F5822A?logo=platformio&logoColor=white)

A modified version of **[Flock-You](https://github.com/colonelpanichacks/flock-you) by ColonelPanic**. This fork adds a build for the DNKey badge with eye-LED alerts, keeps a buzzer build for the Xiao, and adds detection patterns plus test files to replay.

## Features

- **Two radios at once.** Wi-Fi runs in promiscuous mode, hopping channels 1 to 13 every 500 ms, alongside active BLE scanning with NimBLE (a 1 s scan every 5 s).
- **Wi-Fi detection.** Checks 802.11 management frames for:
  - an SSID containing `flock`, `FS Ext Battery`, `Penguin` or `Pigvision` (case-insensitive)
  - a transmitter MAC that starts with a known OUI
- **BLE detection.** Matches the advertised device name against `FS Ext Battery`, `Penguin`, `Flock` or `Pigvision`, or the advertiser MAC against the same OUI list.
- **OUI list.** 20 prefixes: 10 associated with "FS Ext Battery" devices and 10 with Flock Wi-Fi. Penguin OUIs are left out on purpose because they vary by location.
- **Presence tracking.** The first hit triggers an alert. Later hits keep the device "in range". After 30 s with no hits, the firmware goes back to idle.
- **Serial log.** Prints `[DETECTION] <wifi|ble> <ssid/name/mac_prefix> RSSI=<dBm>` at 115200 baud.

## Alerts

| Event | DNKey (NeoPixel eyes) | Xiao ESP32-S3 (buzzer) |
|-------|-----------------------|------------------------|
| Boot | Two blue flashes | Low tone, then high tone (200 Hz / 800 Hz) |
| Idle | Short green blink every 3 s | Silent |
| New detection | Red flash | 3 quick 1 kHz beeps |
| Device still in range | Solid pink | (no further alert) |
| Out of range (30 s) | Eyes off, back to idle blink | Back to silent |

## Hardware

| Target | PlatformIO env | Board | Output |
|--------|----------------|-------|--------|
| DNKey badge (default) | `dnkey_esp32s3` | `esp32-s3-devkitc-1` | 2× WS2812 eyes on GPIO 2, brightness 40 |
| Seeed Xiao ESP32-S3 | `xiao_esp32s3` | `seeed_xiao_esp32s3` | Piezo buzzer on GPIO 3 |

Pins, LED indices and brightness are set as `build_flags` in `platformio.ini` (`NEOPIXEL_DATA_PIN`, `NEOPIXEL_EYE_*`, `BUZZER_PIN`).

## Build & flash

Requires [PlatformIO](https://platformio.org/). Libraries are installed automatically: NimBLE-Arduino 1.4, ArduinoJson 6 and Adafruit NeoPixel.

```bash
git clone https://github.com/DezusAZ/dnkey_flockyou
cd dnkey_flockyou

# DNKey badge
pio run -e dnkey_esp32s3 -t upload

# Seeed Xiao ESP32-S3
pio run -e xiao_esp32s3 -t upload

# Watch detections
pio device monitor -b 115200
```

## Testing with a HackRF

`bletestfiles/` contains BLE advertisement playlists (`<MAC> <adv payload hex> DISCOVERY <interval>`), so you can test detection without real cameras nearby. Copy them to the `bleTX` directory on the SD card of a HackRF running PortaPack firmware, then transmit them near the badge.

| File | Advertised names |
|------|------------------|
| `Flock_tx_DISCOVERY.txt` | `Flock-XXXXXX` / `FLOCK-XXXXXX`, on Flock OUIs |
| `FS_Ext_Battery_tx_DISCOVERY.txt` | `FS Ext Battery`, on FS OUIs |
| `Penguin_tx_DISCOVERY.txt` | `Penguin-<serial>` |
| `Pigvision_tx_DISCOVERY.txt` | `Pigvision-N` |
| `maximum_dots_tx_DISCOVERY.txt` | Other camera names (e.g. `Axis-Q6010-E`, `Sony-SNC-EP520`). The current firmware does **not** match these, so use them as a stress test or false-positive check. |

## How it works

1. `setup()` puts the radio in station mode with no connection, enables promiscuous RX with a callback for management frames, and starts NimBLE active scanning with a callback for each advertisement.
2. Each callback runs the pattern checks. A match goes to `mark_detection_event()`, which logs it, records the time, and fires the alert the first time.
3. `loop()` hops Wi-Fi channels, starts BLE scan windows, runs the idle heartbeat, and handles the 30 s out-of-range timeout.

## Legal / ethical use

This is a **passive** detector. It only listens to broadcast Wi-Fi and BLE traffic and transmits nothing. Use it to learn about and research public surveillance infrastructure, in line with local law. Only transmit the HackRF test files where you are legally allowed to transmit on 2.4 GHz.

## Credits

- **[Flock-You](https://github.com/colonelpanichacks/flock-you)** by ColonelPanic: the original detector concept and firmware this fork is based on.
- [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) and [Adafruit NeoPixel](https://github.com/adafruit/Adafruit_NeoPixel).
