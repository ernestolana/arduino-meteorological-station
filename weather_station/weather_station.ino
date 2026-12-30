/*
 * ============================================================================
 *  ARDUINO UNO METEOROLOGICAL STATION v1.0
 *  Target Board : Arduino Uno R3 (ATmega328P, 5V, 16 MHz)
 *  Display      : TS1620A-17 (ST7066U / HD44780 16x2 Parallel LCD, 4-bit mode)
 *  Sensors      : 1) LM35 Analog Precision Temperature Sensor (A0, optional)
 *                 2) DHT11-2 3-Pin Humidity & Temperature Module (D7)
 *                 3) 5mm CdS Photoresistor / LDR (A1 + 10 kOhm pull-down)
 *                 4) LT1893 5mm 860nm NPN IR Phototransistor (A2 + 10 kOhm load)
 *
 *  Navigation   : - Automatic rotation between sensor screens every 10 seconds
 *                 - Press the onboard Arduino RESET button (preserved via
 *                   ATmega328P .noinit SRAM + checksum) OR an optional
 *                   pushbutton on Pin D2 to skip immediately to the next view.
 *
 *  Required IDE Libraries:
 *    - LiquidCrystal (Built-in to Arduino IDE)
 *    - DHT sensor library by Adafruit (+ dependency: Adafruit Unified Sensor)
 * ============================================================================
 */

#include <Arduino.h>
#include <LiquidCrystal.h>
#include <DHT.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

// ---------------- USER CONFIGURATION ----------------
// Set USE_LM35 to 0 if you choose to skip wiring the LM35 temperature sensor.
// Keep USE_LM35 at 1 (recommended) for +/-0.5 C accuracy & 0.1 C resolution.
#define USE_LM35 1

const unsigned long SCREEN_INTERVAL_MS = 10000UL; // 10 s per LCD view
const unsigned long SENSOR_SAMPLE_MS   = 2000UL;  // 2 s live sensor refresh
const unsigned long DEBOUNCE_MS        = 50UL;    // D2 button debounce

// ---------------- PIN DEFINITIONS -------------------
// TS1620A-17 16x2 LCD (NOTE: On front view with pins at bottom, Pin 1 is RIGHT, Pin 16 is LEFT)
// LCD Pin 1 (VSS) -> GND
// LCD Pin 2 (VDD) -> +5V
// LCD Pin 3 (V0)  -> 10k Potentiometer wiper (or 1k-2.2k fixed resistor to GND)
// LCD Pin 5 (RW)  -> GND
const uint8_t PIN_LCD_RS = 12; // LCD Pin 4
const uint8_t PIN_LCD_E  = 11; // LCD Pin 6
const uint8_t PIN_LCD_D4 = 5;  // LCD Pin 11
const uint8_t PIN_LCD_D5 = 4;  // LCD Pin 12
const uint8_t PIN_LCD_D6 = 3;  // LCD Pin 13
const uint8_t PIN_LCD_D7 = 6;  // LCD Pin 14

const uint8_t PIN_SKIP_BTN = 2;  // Optional momentary button to GND (INPUT_PULLUP)
const uint8_t PIN_DHT      = 7;  // DHT11-2 middle pin ("out")
const uint8_t PIN_LM35     = A0; // LM35 middle pin (Vout, 10.0 mV / degC)
const uint8_t PIN_LDR      = A1; // LDR + 10 kOhm pull-down junction
const uint8_t PIN_IR       = A2; // LT1893 Emitter (long lead) + 10 kOhm pull-down junction

// ---------------- SENSOR CALIBRATION CONSTANTS ------
// 1. Photoresistor (5mm GL5528-class CdS cell, peak ~540 nm):
//    R_LDR = R_10 * (Lux / 10)^(-gamma)  =>  Lux = 10 * (R_10 / R_LDR)^(1 / gamma)
const float LDR_FIXED_OHMS = 10000.0f; // Fixed pull-down resistor on A1 (Ohms)
const float LDR_R10_OHMS   = 15000.0f; // Nominal resistance at 10 lux (10k-20k spec)
const float LDR_GAMMA      = 0.65f;    // Log-log slope (0.6-0.7 datasheet spec)

// 2. LT1893 5mm NPN Silicon IR Phototransistor (water-clear lens, peak 860 nm):
//    Datasheet typ: Ic = 20.0 mA at Ee = 20 mW/cm^2 (Vce = 5V) => ~1.0 mA / (mW/cm^2)
//    1 mW/cm^2 = 10 W/m^2. Swap IR_LOAD_OHMS to 1000.0f or 220.0f for direct outdoor sun.
const float IR_LOAD_OHMS            = 10000.0f; // Emitter load resistor on A2 (Ohms)
const float IR_RESP_MA_PER_MW_CM2   = 1.0f;     // Responsivity: mA per (mW/cm^2)
const float IR_SAT_HEADROOM_MV      = 350.0f;   // Saturation flag when V_A2 >= Vcc - 0.35V

#if USE_LM35
const uint8_t NUM_SCREENS = 4;
#else
const uint8_t NUM_SCREENS = 3;
#endif

// ---------------- WARM-RESET SKIP STATE (.noinit) ---
// Variables in ".noinit" survive pressing the onboard Arduino RESET button,
// allowing the onboard RESET button to act as a "Next Measure" skip button.
struct NoInitNavState {
  uint32_t magic;
  uint8_t  screenIndex;
  uint8_t  checksum;
};

const uint32_t NAV_MAGIC = 0x57535431UL; // "WST1"
__attribute__((section(".noinit"))) NoInitNavState navState;

// ---------------- OBJECTS & RUNTIME DATA ------------
LiquidCrystal lcd(PIN_LCD_RS, PIN_LCD_E, PIN_LCD_D4, PIN_LCD_D5, PIN_LCD_D6, PIN_LCD_D7);
DHT dht(PIN_DHT, DHT11);

// Custom 5x8 degree symbol stored at slot 1 ('\x01') so it can be embedded in C strings
byte DEGREE_GLYPH[8] = {
  0b00110,
  0b01001,
  0b01001,
  0b00110,
  0b00000,
  0b00000,
  0b00000,
  0b00000
};

struct WeatherReadings {
  float   vccMv;
  float   lm35TempC;
  float   dhtTempC;
  float   dhtHumPct;
  bool    dhtValid;
  float   dewPointC;
  float   heatIndexC;
  uint16_t ldrAdc;
  float   ldrLux;
  uint8_t ldrBrightPct;
  const char* ldrLabel;
  uint16_t irAdc;
  float   irCurrentUa;
  float   irIrradianceWm2;
  bool    irSaturated;
  const char* irLabel;
};

WeatherReadings currentData;
unsigned long lastScreenSwitchMs = 0;
unsigned long lastSensorSampleMs = 0;
bool lastBtnState                = HIGH;
bool stableBtnState              = HIGH;
unsigned long lastDebounceMs     = 0;

// ---------------- HELPER FUNCTIONS ------------------

void setScreenIndex(uint8_t idx) {
  navState.screenIndex = idx % NUM_SCREENS;
  navState.magic       = NAV_MAGIC;
  navState.checksum    = (uint8_t)(navState.screenIndex ^ 0xA5U);
}

// Measure actual Arduino 5V rail (AVCC) using ATmega328P internal 1.1V bandgap
// so LM35 (10 mV/C) and LT1893 photocurrent stay accurate even if USB Vbus = 4.75-5.15V.
float readSupplyMillivolts() {
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2); // Allow bandgap reference to settle
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC)) {}
  ADCSRA |= _BV(ADSC); // Second conversion for accuracy
  while (bit_is_set(ADCSRA, ADSC)) {}
  uint16_t adc = ADC;
  if (adc == 0) return 5000.0f;
  float mv = 1125300.0f / (float)adc; // 1.1V * 1023 * 1000
  if (mv < 3800.0f || mv > 5600.0f) return 5000.0f;
  return mv;
#else
  return 5000.0f;
#endif
}

// Discard first ADC read after mux switch to prevent sample-and-hold crosstalk
// across high-impedance dividers (e.g., 1 MOhm dark LDR -> LM35), then average.
uint16_t readAnalogAveraged(uint8_t pin, uint8_t samples) {
  (void)analogRead(pin);
  delayMicroseconds(120);
  uint32_t sum = 0;
  for (uint8_t i = 0; i < samples; i++) {
    sum += (uint16_t)analogRead(pin);
    delayMicroseconds(50);
  }
  return (uint16_t)((sum + (samples / 2)) / samples);
}

// Magnus-Tetens Dew Point approximation (valid 0-60 C, 1-100% RH)
float computeDewPointC(float tempC, float rhPct) {
  if (rhPct < 1.0f) rhPct = 1.0f;
  const float a = 17.27f;
  const float b = 237.7f;
  float alpha = ((a * tempC) / (b + tempC)) + log(rhPct / 100.0f);
  return (b * alpha) / (a - alpha);
}

const char* classifyVisibleLight(float lux) {
  if (lux < 3.0f)    return "DARK";
  if (lux < 40.0f)   return "DIM";
  if (lux < 400.0f)  return "INDOOR";
  if (lux < 2500.0f) return "CLOUDY";
  return "BRIGHT";
}

const char* classifyIrLevel(float wm2, bool saturated) {
  if (saturated)     return "SAT>1kOhm";
  if (wm2 < 0.05f)   return "NONE";
  if (wm2 < 0.50f)   return "LOW";
  if (wm2 < 2.00f)   return "MODERATE";
  return "HIGH";
}

void sampleAllSensors() {
  currentData.vccMv = readSupplyMillivolts();

  // 1. LM35 Precision Analog Temperature (10.0 mV / degC)
#if USE_LM35
  uint16_t lmAdc = readAnalogAveraged(PIN_LM35, 16);
  float lmMv = ((float)lmAdc * currentData.vccMv) / 1023.0f;
  currentData.lm35TempC = lmMv / 10.0f;
#else
  currentData.lm35TempC = NAN;
#endif

  // 2. DHT11-2 Relative Humidity & Temperature
  float h = dht.readHumidity();
  float t = dht.readTemperature();
  if (!isnan(h) && !isnan(t) && h >= 0.0f && h <= 100.0f) {
    currentData.dhtValid  = true;
    currentData.dhtHumPct = h;
    currentData.dhtTempC  = t;
    float refTemp =
#if USE_LM35
      currentData.lm35TempC;
#else
      currentData.dhtTempC;
#endif
    currentData.dewPointC  = computeDewPointC(refTemp, h);
    currentData.heatIndexC = dht.computeHeatIndex(refTemp, h, false);
  } else {
    currentData.dhtValid   = false;
    currentData.dhtHumPct  = NAN;
    currentData.dhtTempC   = NAN;
    currentData.dewPointC  = NAN;
    currentData.heatIndexC = NAN;
  }

  // 3. Photoresistor (LDR) -> Resistance -> Estimated Illuminance (lux) & %
  uint16_t ldrAdc = readAnalogAveraged(PIN_LDR, 8);
  currentData.ldrAdc = ldrAdc;
  currentData.ldrBrightPct = (uint8_t)(((uint32_t)ldrAdc * 100UL + 511UL) / 1023UL);

  if (ldrAdc == 0) {
    currentData.ldrLux = 0.0f;
  } else if (ldrAdc >= 1022) {
    currentData.ldrLux = 99999.0f;
  } else {
    // Ratiometric divider: Vcc cancels out completely
    float rLdr = LDR_FIXED_OHMS * ((float)(1023U - ldrAdc) / (float)ldrAdc);
    float lux  = 10.0f * pow(LDR_R10_OHMS / rLdr, 1.0f / LDR_GAMMA);
    if (lux > 99999.0f) lux = 99999.0f;
    if (lux < 0.0f)     lux = 0.0f;
    currentData.ldrLux = lux;
  }
  currentData.ldrLabel = classifyVisibleLight(currentData.ldrLux);

  // 4. LT1893 860nm IR Phototransistor -> Photocurrent -> Irradiance (W/m^2)
  uint16_t irAdc = readAnalogAveraged(PIN_IR, 8);
  currentData.irAdc = irAdc;
  float irMv = ((float)irAdc * currentData.vccMv) / 1023.0f;
  currentData.irSaturated = (irMv >= (currentData.vccMv - IR_SAT_HEADROOM_MV));

  // I_p [mA] = V_ir [mV] / R_load [Ohms]
  float irMa = irMv / IR_LOAD_OHMS;
  currentData.irCurrentUa = irMa * 1000.0f;

  // Ee [mW/cm^2] = I_p [mA] / Responsivity; 1 mW/cm^2 = 10 W/m^2
  float irMwCm2 = irMa / IR_RESP_MA_PER_MW_CM2;
  currentData.irIrradianceWm2 = irMwCm2 * 10.0f;
  currentData.irLabel = classifyIrLevel(currentData.irIrradianceWm2, currentData.irSaturated);
}

// Print an exact 16-char padded row to prevent ghost characters without lcd.clear() flicker
void printLcdRow(uint8_t row, const char* text) {
  char padded[17];
  size_t len = strlen(text);
  for (uint8_t i = 0; i < 16; i++) {
    padded[i] = (i < len) ? text[i] : ' ';
  }
  padded[16] = '\0';
  lcd.setCursor(0, row);
  lcd.print(padded);
}

void renderCurrentScreen() {
  char row0[24];
  char row1[24];
  char numA[12];
  char numB[12];

  uint8_t logicalScreen = navState.screenIndex % NUM_SCREENS;
  uint8_t badgeNum      = logicalScreen + 1;

#if !USE_LM35
  // Shift screen IDs by +1 when LM35 screen is disabled
  uint8_t viewId = logicalScreen + 1;
#else
  uint8_t viewId = logicalScreen;
#endif

  switch (viewId) {
    case 0: {
      // Screen: LM35 Precision Temperature & Dew Point
      dtostrf(currentData.lm35TempC, 5, 1, numA);
      snprintf(row0, sizeof(row0), "T(LM35): %s\x01" "C", numA);
      if (currentData.dhtValid) {
        dtostrf(currentData.dewPointC, 4, 1, numB);
        snprintf(row1, sizeof(row1), "DewPt:%s\x01" "C %u/%u", numB, badgeNum, NUM_SCREENS);
      } else {
        snprintf(row1, sizeof(row1), "DewPt:--.-\x01" "C %u/%u", badgeNum, NUM_SCREENS);
      }
      break;
    }

    case 1: {
      // Screen: DHT11-2 Humidity, Temperature & Apparent Heat Index
      if (currentData.dhtValid) {
        int rhInt = (int)(currentData.dhtHumPct + 0.5f);
        int tInt  = (int)(currentData.dhtTempC + (currentData.dhtTempC >= 0 ? 0.5f : -0.5f));
        dtostrf(currentData.heatIndexC, 5, 1, numA);
        snprintf(row0, sizeof(row0), "RH:%3d%% T:%3d\x01" "C ", rhInt, tInt);
        snprintf(row1, sizeof(row1), "Feel:%s\x01" "C %u/%u", numA, badgeNum, NUM_SCREENS);
      } else {
        snprintf(row0, sizeof(row0), "DHT11 Read Error");
        snprintf(row1, sizeof(row1), "Check Pin D7 %u/%u", badgeNum, NUM_SCREENS);
      }
      break;
    }

    case 2: {
      // Screen: Photoresistor (Visible Light Illuminance in lux + Regime)
      if (currentData.ldrLux >= 10000.0f) {
        dtostrf(currentData.ldrLux / 1000.0f, 5, 1, numA);
        snprintf(row0, sizeof(row0), "Light: %sklx", numA);
      } else {
        long luxRounded = (long)(currentData.ldrLux + 0.5f);
        snprintf(row0, sizeof(row0), "Light: %5ld lx", luxRounded);
      }
      snprintf(row1, sizeof(row1), "%3u%% %-7s %u/%u",
               currentData.ldrBrightPct, currentData.ldrLabel, badgeNum, NUM_SCREENS);
      break;
    }

    default: {
      // Screen: LT1893 860nm Near-Infrared Irradiance (W/m^2) + Level
      if (currentData.irSaturated) {
        snprintf(row0, sizeof(row0), "IR: >MAX (SAT!) ");
      } else {
        dtostrf(currentData.irIrradianceWm2, 6, 2, numA);
        snprintf(row0, sizeof(row0), "IR:%s W/m2", numA);
      }
      snprintf(row1, sizeof(row1), "Lv:%-9s %u/%u",
               currentData.irLabel, badgeNum, NUM_SCREENS);
      break;
    }
  }

  printLcdRow(0, row0);
  printLcdRow(1, row1);
}

void printSerialTelemetry() {
  Serial.print(F("Screen="));
  Serial.print(navState.screenIndex + 1);
  Serial.print(F("/"));
  Serial.print(NUM_SCREENS);
  Serial.print(F(" | Vcc="));
  Serial.print(currentData.vccMv, 0);
  Serial.print(F("mV"));
#if USE_LM35
  Serial.print(F(" | T_LM35="));
  Serial.print(currentData.lm35TempC, 1);
  Serial.print(F("C"));
#endif
  Serial.print(F(" | DHT_OK="));
  Serial.print(currentData.dhtValid ? F("YES") : F("ERR"));
  if (currentData.dhtValid) {
    Serial.print(F(" RH="));
    Serial.print(currentData.dhtHumPct, 0);
    Serial.print(F("% T_DHT="));
    Serial.print(currentData.dhtTempC, 0);
    Serial.print(F("C DewPt="));
    Serial.print(currentData.dewPointC, 1);
    Serial.print(F("C"));
  }
  Serial.print(F(" | LDR_Lux="));
  Serial.print(currentData.ldrLux, 1);
  Serial.print(F(" ("));
  Serial.print(currentData.ldrLabel);
  Serial.print(F(") | IR_Wm2="));
  Serial.print(currentData.irIrradianceWm2, 2);
  Serial.print(F(" Ip="));
  Serial.print(currentData.irCurrentUa, 1);
  Serial.print(F("uA ("));
  Serial.print(currentData.irLabel);
  Serial.println(F(")"));
}

// ---------------- ARDUINO ENTRY POINTS --------------

void setup() {
  // Check whether this boot was a warm RESET button press vs. cold power-on
  bool warmResetSkip = (navState.magic == NAV_MAGIC) &&
                       (navState.checksum == (uint8_t)(navState.screenIndex ^ 0xA5U)) &&
                       (navState.screenIndex < NUM_SCREENS);

  if (warmResetSkip) {
    // Advance immediately to the next sensor reading upon RESET button press
    setScreenIndex(navState.screenIndex + 1);
  } else {
    setScreenIndex(0);
  }

  pinMode(PIN_SKIP_BTN, INPUT_PULLUP);
  Serial.begin(9600);

  lcd.begin(16, 2);
  lcd.createChar(1, DEGREE_GLYPH);
  dht.begin();

  if (!warmResetSkip) {
    printLcdRow(0, "METEO STATION v1");
    printLcdRow(1, "Initializing... ");
    delay(1200);
  }

  sampleAllSensors();
  renderCurrentScreen();
  printSerialTelemetry();

  unsigned long now = millis();
  lastScreenSwitchMs = now;
  lastSensorSampleMs = now;
}

void loop() {
  unsigned long now = millis();

  // 1. Optional instant-skip button on Pin D2 (active LOW to GND)
  bool reading = digitalRead(PIN_SKIP_BTN);
  if (reading != lastBtnState) {
    lastDebounceMs = now;
  }
  if ((now - lastDebounceMs) > DEBOUNCE_MS) {
    if (reading != stableBtnState) {
      stableBtnState = reading;
      if (stableBtnState == LOW) {
        setScreenIndex(navState.screenIndex + 1);
        renderCurrentScreen();
        lastScreenSwitchMs = now; // Reset 10 s timer after manual skip
      }
    }
  }
  lastBtnState = reading;

  // 2. Periodic live sensor refresh (every 2 seconds)
  if ((now - lastSensorSampleMs) >= SENSOR_SAMPLE_MS) {
    lastSensorSampleMs = now;
    sampleAllSensors();
    renderCurrentScreen();
    printSerialTelemetry();
  }

  // 3. Automatic 10-second screen rotation
  if ((now - lastScreenSwitchMs) >= SCREEN_INTERVAL_MS) {
    lastScreenSwitchMs = now;
    setScreenIndex(navState.screenIndex + 1);
    renderCurrentScreen();
  }
}
