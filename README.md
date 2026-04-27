# Smart IoT Irrigation Controller — ESP32 + FreeRTOS + MQTT

Production-grade wireless irrigation firmware for field deployment.
Built during traineeship at Opulance Technologies.

---

## Features

- **Dual-core FreeRTOS** — MQTT handler on Core 0, sensor 
  acquisition on Core 1
- **12 solenoid valve control** via dual PCF8574 I2C GPIO expanders
- **MQTT cloud connectivity** — LWT, QoS 1, MAC-based topic routing,
  device registration handshake
- **30-slot EEPROM scheduler** — DS3231 RTC with day-of-week 
  filtering and start/end time per valve
- **Manual override + timer priority** arbitration logic
- **Multi-sensor pipeline:**
  - DHT22 — ambient temperature & humidity (I2C)
  - DS18B20 — soil/water temperature (OneWire)
  - Dual capacitive soil moisture sensors with 10-sample 
    rolling average (ADC)
- **SD card logging** — time-stamped per-day sensor files (SPI)
- **WiFi provisioning** — SoftAP + REST API, zero hardcoded 
  credentials (ArduinoJson)
- **Brownout protection** — hardware safety flags for all 
  peripheral modules

---

## Hardware Used

| Component | Interface | Purpose |
|---|---|---|
| ESP32 DevKit | — | Main MCU |
| PCF8574 x2 | I2C (0x20, 0x21) | 12-channel GPIO expansion |
| DS3231 RTC | I2C | Real-time scheduling |
| DHT22 | GPIO | Temp & humidity |
| DS18B20 | OneWire | Soil temperature |
| Capacitive Soil Sensor x2 | ADC | Soil moisture |
| SD Card Module | SPI | Data logging |
| 12-channel Relay Board | GPIO (via PCF8574) | Valve control |

---

## MQTT Topic Structure

```
project/irrigation/{MAC}/status      → Device online/offline (LWT)
project/irrigation/{MAC}/register    → Device registration payload
project/irrigation/{MAC}/time        → Server time sync (IST)
project/irrigation/{MAC}/valve_{N}   → Manual valve control (1-12)
project/irrigation/{MAC}/timer       → Schedule: id/start/end/valve/status/days
project/irrigation/{MAC}/delete      → Delete schedule by ID
project/irrigation/{MAC}/soilsensor1 → Soil moisture 1 (published)
project/irrigation/{MAC}/dhthum      → Humidity (published)
project/irrigation/{MAC}/dhttemp     → DHT temperature (published)
project/irrigation/{MAC}/ds18b20     → DS18B20 temperature (published)
```

---

## Architecture

```
Core 0 (MQTT Task)          Core 1 (Main Loop)
─────────────────           ──────────────────
WiFi connection             Sensor read (3s interval)
MQTT reconnect loop         SD card log (60s interval)  
client.loop()               Timer/schedule check (1s)
Callback handler            Reset button handler
```

---

##  Build & Flash

1. Install Arduino IDE with ESP32 board support
2. Install libraries: PubSubClient, ArduinoJson, DHT, 
   DallasTemperature, RTClib, Adafruit_PCF8574, SD
3. Flash via USB — device auto-starts provisioning on first boot
4. Connect to `OPULANCE-{MAC}` WiFi AP
5. POST to `http://192.168.4.1/provision` with JSON:
   `{"ssid":"your_wifi","password":"your_pass"}`

---

## Status

| Module | Status |
|---|---|
| Firmware | ✅ Complete |
| MQTT tested | ✅ MQTTx verified |
| Frontend dashboard | 🔄 In development |
| Field deployment | 🔄 Pending |

---

## Author

**Muhammed Saleekh K** — Embedded Systems Engineer Trainee  
[LinkedIn](https://www.linkedin.com/in/muhammed-saleekh-k) · 
[GitHub](https://github.com/Muhammed-saleekh-k)
