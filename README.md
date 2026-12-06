# Fan Sensing Hub

ESP8266-based fan sensing and climate-aware PWM control hub with:

- RPM monitoring for up to 8 fans
- MQTT ingest of climate values from KNX/ioBroker topics
- Smart automatic fan PWM control
- Manual PWM override from the web UI
- Live dashboard with RPM and PWM history

## Platform

- Board: NodeMCU v2 (ESP8266)
- PlatformIO environment: nodemcuv2
- Framework: Arduino

See [platformio.ini](platformio.ini).

## Features

- Tachometer input monitoring on 8 GPIOs (2 pulses per revolution expected)
- Web UI with:
  - live fan RPM chart
  - 30-minute RPM/PWM history chart
  - climate status panel (dome and outdoors)
  - manual override controls
- MQTT integration:
  - subscribes to KNX/ioBroker climate topics
  - publishes RPM and calculated climate data
- Internal/external PWM source selection
- Internal PWM inversion for open-collector low-side switching
- Automatic PWM startup floor logic:
  - values below 20% are forced to 0% (fans do not reliably start below that)

## GPIO Mapping

### Fan tachometer inputs

Configured in [src/main.cpp](src/main.cpp#L17).

| Fan | GPIO |
|-----|------|
| 1 | 0 |
| 2 | 13 |
| 3 | 12 |
| 4 | 14 |
| 5 | 2 |
| 6 | 3 |
| 7 | 4 |
| 8 | 5 |

### PWM control

- Internal PWM output: GPIO15
- PWM source select: GPIO16
  - LOW: external analog source
  - HIGH: internal PWM source

PWM constants are defined in [src/main.cpp](src/main.cpp#L20).

## PWM Behavior

### Internal PWM inversion

The internal PWM duty is inverted to match open-collector low-side switching hardware.

### Auto control threshold

Automatic PWM uses climate-derived scoring. If the computed value is below 20%, it is set to 0%.

### Startup defaults

- Internal PWM mode starts enabled
- Manual PWM value starts at 0%
- Manual override is not active until set via UI/API

## Climate Inputs (MQTT Subscribe)

Main configured topics are in [src/main.cpp](src/main.cpp#L30):

- knx.0.Sensoren.Raumtemperaturen.Raumtemperatur_Sternwarte_Kuppel
- knx.0.Sensoren.Relative_Luftfeuchtigkeit.Relative_Luftfeuchte_Kuppel
- knx.0.Sensoren.Relative_Luftfeuchtigkeit.Relative_Luftfeuchte_Dach
- knx.0.Sensoren.Wetterstation_Universal.Luftdruck
- knx.0.Sensoren.Wetterstation_Universal.Temperatur
- knx.0.Sensoren.Absolute_Luftfeuchtigkeit.Absolute_Luftfeuchte_Dach
- knx.0.Sensoren.Absolute_Luftfeuchtigkeit.Absolute_Luftfeuchte_Kuppel

Slash-based and leading-slash topic variants are also subscribed for compatibility.

## MQTT Publish Topics

Published periodically by firmware:

- sternwarte/luefter/fan1 ... sternwarte/luefter/fan8
- sternwarte/climate/dew_point_dome_c
- sternwarte/climate/dew_point_outdoors_c
- sternwarte/climate/abs_humidity_dome_gm3
- sternwarte/climate/abs_humidity_outdoors_gm3
- sternwarte/luefter/smart_pwm_percent

## Web Endpoints

- GET / : dashboard page
- GET /data : JSON with RPM, PWM, MQTT status, and climate values
- GET /set_pwm : control endpoint
  - protected with HTTP basic auth (web_user/web_pass in include/local_secrets.h)
  - internal=0|1
  - speed=0..100
  - stop_override=1

## OTA Firmware Update

ArduinoOTA is enabled in firmware and protected by ota_password from include/local_secrets.h.

### Current OTA configuration

The OTA environment in [platformio.ini](platformio.ini) is preconfigured for the validated setup:

- upload_port = domefancontroller.ww.minixhofer.com
- upload_protocol = espota
- upload_flags include:
  - --auth=...
  - --host_ip=10.1.0.5
  - --host_port=3232

The fixed host_ip and host_port prevent callback path issues on PCs with multiple adapters (VPN, Hyper-V, WSL, additional WLAN adapters).

### Standard OTA command

```sh
platformio run --environment nodemcuv2_ota --target upload
```

If upload output shows `Authenticating...OK` and then `No response from device`, this is often a host-side firewall or adapter routing issue on the PC (not a device password issue).

### Resolved issue: "Authenticating...OK" followed by "No response from device"

If OTA auth succeeds but upload stalls, the typical root cause is callback traffic blocked on the host PC.

Validated fix:

1. Keep fixed callback settings in [platformio.ini](platformio.ini) (host_ip and host_port).
2. Ensure Windows Firewall allows inbound UDP and TCP on port 3232 for Private profile.
3. Ensure inbound allow for PlatformIO Python on Private profile.
4. Temporarily disconnect VPN/tunnel adapters during OTA upload.

Detection note: the firmware cannot directly detect PC firewall blocking. Use host-side heuristic instead: if auth succeeds but no transfer starts, treat it as callback path blocked on the host.

Reference: [OTA_DIAGNOSTIC_GUIDE.md](OTA_DIAGNOSTIC_GUIDE.md)

## Build and Upload

From project root:

```sh
platformio run --environment nodemcuv2
platformio run --target upload --environment nodemcuv2 --upload-port COM10
```

After boot, open serial monitor at 115200 baud and use the printed IP to access the dashboard.

## Configuration

Secrets are loaded from [include/local_secrets.h](include/local_secrets.h), which is gitignored.

Setup:

1. Copy [include/local_secrets.example.h](include/local_secrets.example.h) to include/local_secrets.h.
2. Fill in your WiFi, MQTT, and optional MAC validation values.

Do not commit include/local_secrets.h.

## Project Structure

- [src/main.cpp](src/main.cpp): main firmware
- [platformio.ini](platformio.ini): PlatformIO env and dependencies
- [include/README](include/README)
- [lib/README](lib/README)
- [test/README](test/README)