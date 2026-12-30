# Arduino Uno R3 Meteorological Station (v2.1)

Firmware, non-volatile EEPROM ring-buffer logger, Web Serial and Python AI dataset downloader, wiring schematic, and C++17 verification tests for an Arduino Uno R3 meteorological station with a 16x2 character LCD.

## Assembled Prototype and Live Operation

Bench prototype running on a Wish Board WBP 306 breadboard, cycling every 10 seconds across calibrated telemetry views with instant screen-skipping via the onboard `RESET` button and autonomous non-volatile EEPROM logging.

<p align="center">
  <img src="operation_photos/01_assembled_station_breadboard.jpg" alt="Assembled Arduino Uno R3 Meteorological Station on Breadboard" width="88%" />
</p>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="operation_photos/02_screen_1_lm35_temp_dewpoint.jpg" alt="View 1/4: LM35 Precision Temperature and Dew Point" width="100%" /><br />
      <sub><b>Temperature &amp; Dew Point:</b> <code>LM35</code> (<code>23.4 °C</code>) and dew point (<code>14.7 °C</code>)</sub>
    </td>
    <td align="center" width="50%">
      <img src="operation_photos/03_screen_2_dht11_humidity_feel.jpg" alt="View 2/4: DHT11 Relative Humidity and Heat Index" width="100%" /><br />
      <sub><b>Humidity &amp; Heat Index:</b> <code>DHT11-2</code> (<code>58%</code>), ambient temp, and feel (<code>23.3 °C</code>)</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="operation_photos/04_screen_3_ldr_visible_light_lux.jpg" alt="View 3/4: CdS Photoresistor Illuminance in Lux" width="100%" /><br />
      <sub><b>Visible Light:</b> Estimated illuminance (<code>633 lx</code>, <code>91% CLOUDY</code>)</sub>
    </td>
    <td align="center" width="50%">
      <img src="operation_photos/05_screen_4_lt1893_ir_irradiance.jpg" alt="View 4/4: LT1893 860nm Near-IR Irradiance" width="100%" /><br />
      <sub><b>Near-IR Radiation:</b> <code>860 nm</code> irradiance (<code>2.85 W/m²</code>, <code>HIGH</code>)</sub>
    </td>
  </tr>
</table>

## v2.1 Non-Volatile Storage & AI Dataset Pipeline

Version 2.1 turns the standalone Arduino Uno R3 (`1,024-byte` internal `EEPROM`, zero external SD hardware required) into an anti-aliased environmental data logger ready for machine learning training and evaluation:

- **Two-Stage Anti-Aliased Sampling (`2 s` sub-sampling into `300 s` / `5 min` commits)**: Sensors are sampled every `2 seconds` (`0.5 Hz`) into a running SRAM boxcar accumulator and committed to non-volatile `EEPROM` every **`300 seconds` (`5 minutes`)** by default (configurable from `10 s` to `3600 s` live over USB).
- **Wear-Leveled 144-Record Ring Buffer (`12.0 h` at `5 min`, `24.0 h` at `10 min`)**: Uses a `16-byte` config block plus **`144` records × `7 bytes`** (`1,008 bytes`, totaling `1,024 bytes` exact). Each record bit-packs `LM35` (`0.1 °C`), `DHT11` humidity (`1%`) and temperature (`1 °C`), `10-bit` `LDR` ADC, `Vcc`-normalized `10-bit` `IR` ADC, saturation flag, and `Vcc` into `48 bits`, paired with a `1-byte` 3-generation wrap tag (`1`, `2`, `3`, or `0xFF` empty) so zero fixed-address pointer bytes wear out (`>136 years` rated EEPROM endurance at `5-minute` logging).
- **Backward Timestamp Inference & Transactional Clear**: Upon connecting to any laptop, `tools/download_weather_data.py` or `tools/weather_station_downloader.html` pulls the CRC-16/CCITT verified buffer at `115200 baud` in under `1 second`, infers every sample timestamp from `t_k = T_download - (N - 1 - k) * sampling_interval_s`, exports **`.csv`**, **`.jsonl`**, **`_manifest.json`** (and **`.parquet`** when `pyarrow` is installed) with diurnal `sin/cos` time encodings, and sends `CLEAR` to wipe Arduino `EEPROM` only after disk writes are verified.

### Downloading Data & Clearing Arduino Memory

1. **Zero-Dependency Python CLI (Windows `COMx`, macOS, Linux — no `pip install` needed)**:
   ```bash
   python3 tools/download_weather_data.py --clear
   ```
   Optional flags: `--set-interval 600` (switches to `10-minute` / `24.0-hour` capacity), `--test-sample` (forces an immediate EEPROM commit for bench testing), or `--port COM3`.
2. **Browser Web Serial Studio (Zero Python Packages Required)**:
   ```bash
   python3 tools/download_weather_data.py --serve
   ```
   Opens `http://localhost:8765/weather_station_downloader.html` in Chrome or Edge. Click **Connect Arduino USB**, then **Pull EEPROM & Export** to download `.csv`, `.jsonl`, and `_manifest.json` and auto-clear EEPROM. On restricted machines, paste any Serial Monitor `DUMP` output directly into the **Paste Serial DUMP** tab.

## Wiring Schematic

![Wiring Schematic](arduino_weather_station_wiring.png)

## Repository Layout

```text
arduino-meteorological-station/
├── weather_station/
│   └── weather_station.ino                  # v2.1 Arduino Uno R3 firmware + EEPROM logger
├── tools/
│   ├── download_weather_data.py             # Cross-platform CLI downloader & localhost server
│   └── weather_station_downloader.html      # Self-contained Web Serial & Paste-Dump AI Studio
├── arduino_weather_station_wiring.png       # Complete orthogonal wiring schematic
├── operation_photos/                        # Live assembled breadboard & 4 LCD telemetry views
├── hardware_photos/                         # Reference photos of kit components & LCD PCB
├── tests/                                   # Host C++17 EEPROM, CRC-16 & 16x2 LCD test suite
├── .github/workflows/certify.yml            # Automated C++17 + Python pipeline CI check
├── .gitignore
├── LICENSE
└── README.md
```

## Hardware Pinout & Electrical Summary

| Subsystem | Component Pin / Lead | Arduino Uno / Rail | Notes |
| :--- | :--- | :--- | :--- |
| LCD Power & Ground | `1 (VSS)`, `5 (RW)`, `16 (K)` | `GND` | Match PCB `1` and `16` markings |
| LCD Supply & LED+ | `2 (VDD)`, `15 (A)` | `+5V` | Onboard `R8 = 100 Ω` limits LED current |
| LCD Contrast | `3 (V0)` | `10 kΩ` Pot wiper | Outer pot legs to `+5V` and `GND` |
| LCD 4-Bit Bus | `4(RS)`, `6(E)`, `11(D4)`, `12(D5)`, `13(D6)`, `14(D7)` | `D12`, `D11`, `D5`, `D4`, `D3`, `D6` | Leave LCD Pins `7` to `10` open |
| Sensors & Skip | `LM35 Out`, `LDR Mid`, `LT1893 Emit`, `DHT out`, `Opt. Btn` | `A0`, `A1`, `A2`, `D7`, `D2` | `A1` and `A2` each use `10 kΩ` to `GND` |

Continuous draw at `5.0 V` is **`65 mA` to `75 mA`** (**`0.33 W` to `0.38 W`**). Flash `weather_station/weather_station.ino` in Arduino IDE 2.x (with **DHT sensor library by Adafruit** installed) and use `115200 baud` in Serial Monitor or the downloader tools (`STATUS`, `DUMP`, `CLEAR`, `COMMIT_NOW`, `INTERVAL <10..3600>`).
