# ESP32 Vehicle Accident Detection and Driver Behaviour Monitoring System

An ESP32 based in-vehicle unit that detects crashes, sends SOS and accident alerts with the vehicle's location, and scores driving behaviour. Data is uploaded to Firebase Realtime Database over Wi-Fi and shown on a web dashboard.

Embedded Systems terminal project.

## Features

- Crash detection from the IMU (above 4 g on two consecutive samples)
- 10 second countdown with buzzer, cancellable by the driver
- Manual SOS with a single button press
- Sensor loss or sensor reset right after a hard hit is also treated as a crash
- GPS location in every alert, falling back to the last known position
- Harsh braking, acceleration, cornering and overspeed detection with a score out of 100
- Alerts are retried until uploaded (held in RAM, so they are lost on power off)
- Web dashboard with live status, map, alert history and driver score

## How it works

| State | Trigger | Buzzer | Button |
|---|---|---|---|
| Idle | Normal driving | Off | Sends SOS |
| Countdown | Crash detected | Fast beeping | Cancels |
| Alert | Countdown expired or SOS | Slow beeping | Clears the alert |

After a cancel or clear, new crash triggers are ignored for 3 seconds.

## Hardware

| Ref | Component |
|---|---|
| U1 | ESP32 DevKit V1 (30-pin) |
| U2 | MPU6050 IMU module (GY-521) |
| U3 | NEO-6M GPS module with antenna |
| U4 | TP4056 Li-ion charger module with protection |
| BT1 | 1S Li-ion rechargeable battery, 3.7 V |
| S1 | SPST on/off switch |
| SW1 | Push button (SOS / cancel) |
| BZ1 | Active buzzer |
| Q1 | BC547 NPN transistor |
| R1 | 1 k resistor |
| C1, C3, C4 | 100 nF ceramic capacitors |
| C2 | 100 uF electrolytic capacitor |

## Circuit diagram

![Circuit diagram](hardware/circuit_diagram.png)

### Connections

| From | To |
|---|---|
| MPU6050 SDA | GPIO22 |
| MPU6050 SCL | GPIO21 |
| MPU6050 VCC | 3V3 |
| NEO-6M TX | GPIO26 |
| NEO-6M RX | GPIO27 (optional, needed only to set the 5 Hz rate) |
| NEO-6M VCC | 3V3 |
| Push button | GPIO32 to GND (internal pull-up) |
| Buzzer driver | GPIO33 through 1 k to BC547 base |
| All grounds | Common GND |

### Power notes

- The battery feeds the ESP32 VIN pin through the TP4056 output and S1, so the on-board regulator produces 3V3.
- There is no boost converter, so VIN is below the usual 5 V. The on-board regulator needs headroom, and the ESP32 may reset during Wi-Fi transmission, especially on a partly discharged battery.
- The firmware limits Wi-Fi transmit power to 11 dBm to reduce current peaks. This shortens Wi-Fi range.
- Never connect the battery directly to the 3V3 pin. A full cell is 4.2 V and the ESP32 limit is 3.6 V.
- Switch S1 off while charging, and before plugging USB into the ESP32.

## Firmware setup

Built for ESP-IDF v6.0.3, target `esp32`.

1. Place the firmware in `main/main.c`.
2. Edit the values at the top of the file: `WIFI_SSID`, `WIFI_PASS`, `FIREBASE_URL`, `DEVICE_ID`. Do not commit your real Wi-Fi password.
3. Use this `main/CMakeLists.txt`:

```cmake
idf_component_register(SRCS "main.c" INCLUDE_DIRS "." PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_driver_i2c esp_timer esp_wifi esp_event esp_netif nvs_flash esp_http_client mbedtls log)
```

4. Use this `CMakeLists.txt` in the project root:

```cmake
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(accident_main)
```

5. In menuconfig, set flash size to 4 MB and the partition table to "Single factory app (large)".
6. Build, flash and monitor.
7. Keep the unit flat and still for a few seconds at power on so the IMU can calibrate.

### Tunable settings

| Setting | Default | Meaning |
|---|---|---|
| `CRASH_G` | 4.0 g | Crash threshold |
| `COUNTDOWN_MS` | 10000 | Time to cancel an alert |
| `FWD_AXIS`, `FWD_SIGN` | X, +1 | IMU axis pointing forward in the vehicle |
| `BENCH_TEST` | 1 | 1 counts harsh events without vehicle movement. Set to 0 for road use |
| `SPEED_LIMIT_KMH` | 80 | Overspeed limit |
| `GPS_MIN_SATS`, `GPS_MAX_HDOP` | 5, 2.5 | Minimum GPS fix quality |

### Driver score

Score starts at 100 and resets on reboot.

| Event | Condition | Penalty |
|---|---|---|
| Harsh braking | above 0.35 g for 200 ms | 4 |
| Harsh acceleration | above 0.30 g for 200 ms | 3 |
| Harsh cornering | above 0.35 g for 200 ms | 3 |
| Overspeed | above 80 km/h for 3 s | 5 |

## Dashboard setup

1. Create a Firebase project and a Realtime Database.
2. In `dashboard/index.html`, set `DB` to your database URL and `DEVICE` to the same value as `DEVICE_ID`.
3. Publish the file with GitHub Pages, or open it in a browser.

The device sends live data every 5 seconds to `/devices/<DEVICE_ID>/live` and alerts to `/alerts`. The dashboard polls every 3 seconds and uses Leaflet with OpenStreetMap.

## Repository layout

```
.
├── CMakeLists.txt
├── main/
│   ├── CMakeLists.txt
│   └── main.c
├── dashboard/
│   └── index.html
├── hardware/
│   ├── circuit_diagram.png
│   └── circuit_diagram.svg
└── README.md
```

## Limitations

- Needs a Wi-Fi network (for example a phone hotspot). There is no GSM module.
- The database is accessed without authentication. This is a prototype and is not suitable for real location data without proper security rules.
- Crash and behaviour thresholds have not been validated against real crash data.
