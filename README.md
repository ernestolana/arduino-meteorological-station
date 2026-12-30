# Arduino Uno R3 Meteorological Station (v1.0)

Firmware, wiring schematic, optical sensor transformations, and host C++17 verification tests for an Arduino Uno R3 meteorological station displaying real-time environmental telemetry on a 16x2 parallel character LCD.

![Wiring Schematic](arduino_weather_station_wiring.png)

## Overview

The station samples four environmental sensors every 2 seconds and rotates automatically through four formatted 16x2 LCD views every 10 seconds:

1. **Precision Temperature and Dew Point (`LM35` + `DHT11-2`)**: `0.1 °C` resolution temperature (`±0.5 °C` typical accuracy) paired with Magnus-Tetens dew point.
2. **Relative Humidity and Heat Index (`DHT11-2`)**: Relative humidity (`20%` to `90% RH`), digital ambient temperature, and apparent temperature (`Feel`).
3. **Visible Light Illuminance (`GL5528` CdS Photoresistor)**: Ratiometric resistance inversion into estimated illuminance (`lx` / `klx`), relative brightness (`0%` to `100%`), and ambient regime (`DARK`, `DIM`, `INDOOR`, `CLOUDY`, `BRIGHT`).
4. **Near-Infrared Irradiance (`LT1893` `860 nm` NPN Phototransistor)**: Calibrated emitter photocurrent transformed into `860 nm`-equivalent irradiance (`W/m²`) with collector-emitter saturation detection.

Manual screen skipping works out of the box via the **onboard Arduino `RESET` button** (using a checksummed `.noinit` SRAM state structure that survives warm resets while resetting cleanly on cold power-up) as well as an **optional momentary pushbutton** wired between Digital Pin `D2` and `GND`.

## Repository Layout

```text
arduino-meteorological-station/
├── weather_station/
│   └── weather_station.ino              # Production Arduino Uno R3 firmware
├── arduino_weather_station_wiring.png   # Complete orthogonal wiring schematic
├── hardware_photos/                     # Reference photos of kit components & LCD PCB
│   ├── 01_components_kit_overview.png
│   ├── 02_photoresistor_ldr_closeup.png
│   └── 03_lcd_TS1620A_17_pcb_back.png
├── tests/                               # Host C++17 simulation & 16x2 LCD boundary tests
│   ├── certify_firmware.cpp
│   ├── mock_arduino_env.hpp
│   └── mock_inc/
├── .github/workflows/certify.yml        # Automated CI build & boundary check
├── .gitignore
├── LICENSE
└── README.md
```

## Bill of Materials

### Core Components
- **Arduino Uno R3** (`ATmega328P`, `5 V` logic, `16 MHz`) with USB Type-A to Type-B cable
- **`TS1620A-17 V2` 16x2 Character LCD** (`ST7066U-0A` / `HD44780` compatible, bottom 16-pin header, onboard `R8 = 100 Ω` LED backlight resistor)
- **`DHT11-2` 3-Pin Breakout Module** (integrated pull-up resistor on data line)
- **`LM35` Precision Analog Temperature Sensor** (`TO-92`, `10.0 mV/°C`, optional via `#define USE_LM35 0`)
- **5 mm CdS Photoresistor / LDR** (`GL5528` class, `540 nm` peak)
- **`LT1893` 5 mm NPN Silicon Phototransistor** (water-clear lens, `860 nm` peak)

### Required Passive and Prototyping Parts
- **1x Solderless breadboard** and **~20x male-to-male jumper wires**
- **2x `10 kΩ` fixed resistors** (`A1` photoresistor pull-down and `A2` `LT1893` emitter load, swap `A2` to `1 kΩ` or `220 Ω` for direct outdoor sun)
- **1x `10 kΩ` potentiometer** (or a `1.5 kΩ` to `2.2 kΩ` fixed resistor from LCD Pin `3` to `GND`) for LCD contrast
- **Optional**: 1x tactile pushbutton between `D2` and `GND`

## Hardware Orientation and Pinout

1. **`TS1620A-17` Bottom Header**: Viewing the LCD from the front with pins along the bottom edge, **Pin 16 (`K`) is on the far LEFT and Pin 1 (`VSS`) is on the far RIGHT**. Never leave Pin `3` (`V0`) floating, or characters will remain invisible.
2. **`LT1893` Phototransistor**: The **shorter lead** on the **flat-rimmed side** of the lens is the **Collector (`+5V`)**. The **longer lead** is the **Emitter (`A2` + `10 kΩ` to `GND`)**.
3. **`DHT11-2` Module**: Follow the PCB silkscreen strictly: `+` to `+5V`, `out` to `D7`, and `-` to `GND`.
4. **`LM35` (`TO-92`)**: Facing the flat printed side with leads pointing downward, Left is `+5V`, Middle is `A0`, and Right is `GND`.

| Subsystem | Component Pin / Lead | Arduino Uno / Rail | Notes |
| :--- | :--- | :--- | :--- |
| LCD Power & Ground | `1 (VSS)`, `5 (RW)`, `16 (K)` | `GND` | Pin `1` is far right on front view |
| LCD Supply & LED+ | `2 (VDD)`, `15 (A)` | `+5V` | Onboard `R8 = 100 Ω` limits LED current |
| LCD Contrast | `3 (V0)` | `10 kΩ` Pot wiper | Outer pot legs to `+5V` and `GND` |
| LCD 4-Bit Bus | `4(RS)`, `6(E)`, `11(D4)`, `12(D5)`, `13(D6)`, `14(D7)` | `D12`, `D11`, `D5`, `D4`, `D3`, `D6` | Leave LCD Pins `7` to `10` open |
| Sensors & Skip | `LM35 Out`, `LDR Mid`, `LT1893 Emit`, `DHT out`, `Opt. Btn` | `A0`, `A1`, `A2`, `D7`, `D2` | `A1` and `A2` each use `10 kΩ` to `GND` |

## Signal Transformations and Power Budget

- **Internal `Vcc` Calibration and Mux Settling**: The firmware measures actual `AVCC` (`vccMv`) against the internal `1.1 V` bandgap reference and discards a dummy ADC sample with a `120 μs` settling delay on every channel switch to prevent sample-and-hold crosstalk.
- **Photoresistor Illuminance (`A1`)**: Computes ratiometric resistance `R_LDR = 10000 × (1023 - ADC) / ADC` and evaluates `Lux = 10 × (15000 / R_LDR)^(1 / 0.65)`. Uncalibrated `GL55`-series cells carry a `10 kΩ` to `20 kΩ` spread at `10 lux`, so lux values provide a relative photometric estimate.
- **Near-IR Irradiance (`A2`)**: Computes photocurrent `I_P (mA) = V_A2 (mV) / R_load (Ω)` and applies the `LT1893` nominal sensitivity (`20.0 mA` at `20 mW/cm²`, where `1 mW/cm² = 10 W/m²`) to report `E_e (W/m²) = 10 × I_P (mA)`.
- **Electrical Power**: Continuous draw at `5.0 V` is **`65 mA` to `75 mA`** (**`0.33 W` to `0.38 W`**). Any standard `5 V` USB port (`500 mA`) or `7 V` to `12 V` DC center-positive barrel adapter (`≥ 250 mA`, `9 V` recommended) powers the station cleanly.

## Setup and Upload (Arduino IDE 2.x)

1. Install [Arduino IDE 2.x](https://www.arduino.cc/en/software).
2. Open **Library Manager**, search for **`DHT sensor library`**, install **DHT sensor library by Adafruit**, and click **Install All** to include **Adafruit Unified Sensor**.
3. Open `weather_station/weather_station.ino` in Arduino IDE (adjust `#define USE_LM35` on line 27 to `0` only if omitting the `LM35`).
4. Connect the Arduino Uno via USB (you can safely flash the bare board before connecting the breadboard, then unplug USB while wiring).
5. Select **Board: Arduino Uno** and your serial port under **Tools**, click **Upload**, and open **Serial Monitor** at **`9600 baud`** to inspect live telemetry.

## Running Host Firmware Tests

To verify all 16x2 LCD string widths, `.noinit` warm-reset navigation, `D2` button debouncing, and fault/saturation edge cases on any desktop with `g++`:

```bash
g++ -std=c++17 -Wall -Wextra -Werror -Itests/mock_inc -Itests tests/certify_firmware.cpp -o /tmp/certify_firmware
/tmp/certify_firmware
```
