/*
 * ============================================================================
 *  ARDUINO UNO METEOROLOGICAL STATION v2.1 (NON-VOLATILE AI DATA LOGGER)
 *  Target Board : Arduino Uno R3 (ATmega328P, 5V, 16 MHz, 1024-Byte EEPROM)
 *  Display      : TS1620A-17 (ST7066U / HD44780 16x2 Parallel LCD, 4-bit mode)
 *  Sensors      : 1) LM35 Analog Precision Temperature Sensor (A0, optional)
 *                 2) DHT11-2 3-Pin Humidity & Temperature Module (D7)
 *                 3) 5mm CdS Photoresistor / LDR (A1 + 10 kOhm pull-down)
 *                 4) LT1893 5mm 860nm NPN IR Phototransistor (A2 + 10 kOhm load)
 *
 *  v2.1 Reliability & Storage Architecture:
 *    - Reset-proof .noinit SRAM timer & boxcar accumulator (protected by
 *      CRC-16/CCITT) so pressing the onboard RESET button to skip LCD screens
 *      or opening USB Serial Monitor (DTR reset) NEVER resets the logging
 *      countdown or discards accumulated sub-samples.
 *    - Immediate initial baseline record after 10 s stabilization whenever
 *      EEPROM buffer is empty (0/144 -> 1/144 in 10 s), followed by uniform
 *      300 s (5 min) anti-aliased interval commits across 144 records (12.0 h).
 *    - Live countdown ("Nxt: 284s") displayed on LCD Screen 5/5.
 *    - Framed CRC-16/CCITT USB Serial protocol (115200 baud):
 *      STATUS | DUMP | CLEAR | COMMIT_NOW | INTERVAL <sec> | HELP
 * ============================================================================
 */

#include <Arduino.h>
#include <LiquidCrystal.h>
#include <DHT.h>
#include <EEPROM.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

// ---------------- USER CONFIGURATION ----------------
#define USE_LM35 1

const uint16_t DEFAULT_LOG_INTERVAL_SEC = 300U;   // 300 s (5 min) => 12.0 h across 144 records
const uint16_t INITIAL_WARMUP_SEC       = 10U;    // Commit Record #1 after 10 s when buffer is empty
const unsigned long SCREEN_INTERVAL_MS  = 10000UL; // 10 s LCD screen rotation
const unsigned long SENSOR_SAMPLE_MS    = 2000UL;  // 2 s sub-sampling & live LCD refresh
const unsigned long DEBOUNCE_MS         = 50UL;    // Pin D2 button debounce
const long SERIAL_BAUD                  = 115200L; // Fast <1 s full-buffer USB transfer

// ---------------- PIN DEFINITIONS -------------------
const uint8_t PIN_LCD_RS   = 12;
const uint8_t PIN_LCD_E    = 11;
const uint8_t PIN_LCD_D4   = 5;
const uint8_t PIN_LCD_D5   = 4;
const uint8_t PIN_LCD_D6   = 3;
const uint8_t PIN_LCD_D7   = 6;

const uint8_t PIN_SKIP_BTN = 2;
const uint8_t PIN_DHT      = 7;
const uint8_t PIN_LM35     = A0;
const uint8_t PIN_LDR      = A1;
const uint8_t PIN_IR       = A2;

// ---------------- CALIBRATION CONSTANTS -------------
const float LDR_FIXED_OHMS          = 10000.0f;
const float LDR_R10_OHMS            = 15000.0f;
const float LDR_GAMMA               = 0.65f;

const float IR_LOAD_OHMS            = 10000.0f;
const float IR_RESP_MA_PER_MW_CM2   = 1.0f;
const float IR_SAT_HEADROOM_MV      = 350.0f;

#if USE_LM35
const uint8_t NUM_SCREENS = 5;
#else
const uint8_t NUM_SCREENS = 4;
#endif

// ---------------- EEPROM RING BUFFER LAYOUT ---------
// 16-byte config [0..15] + 144 x 7-byte records [16..1023] = 1024 bytes exact.
const uint16_t EEPROM_CFG_ADDR   = 0U;
const uint16_t EEPROM_RING_ADDR  = 16U;
const uint8_t  RECORD_SIZE_BYTES = 7U;
const uint8_t  MAX_RECORDS       = 144U;
const uint32_t CFG_MAGIC         = 0x57534C32UL; // "WSL2"
const uint8_t  SLOT_EMPTY_TAG    = 0xFFU;

// ---------------- WARM-RESET PERSISTENT SRAM (.noinit) ---
// Survives onboard RESET button screen skips and USB Serial DTR auto-resets!
struct NoInitNavState {
  uint32_t magic;
  uint8_t  screenIndex;
  uint8_t  checksum;
};

struct NoInitLoggerState {
  uint32_t magic;
  uint16_t elapsedSec;      // Seconds accumulated in current logging window
  uint16_t subCount;        // Number of 2s sub-samples accumulated
  uint16_t dhtValidCount;
  float    sumVccMv;
  float    sumLm35C;
  float    sumDhtHum;
  float    sumDhtTemp;
  uint32_t sumLdrAdc;
  uint32_t sumIrNormAdc;
  uint8_t  anyIrSat;
  uint16_t crc16;
};

const uint32_t NAV_MAGIC = 0x57535432UL; // "WST2"
const uint32_t LOG_MAGIC = 0x4C475332UL; // "LGS2"

__attribute__((section(".noinit"))) NoInitNavState    navState;
__attribute__((section(".noinit"))) NoInitLoggerState logState;

// ---------------- OBJECTS & RUNTIME STATE -----------
LiquidCrystal lcd(PIN_LCD_RS, PIN_LCD_E, PIN_LCD_D4, PIN_LCD_D5, PIN_LCD_D6, PIN_LCD_D7);
DHT dht(PIN_DHT, DHT11);

byte DEGREE_GLYPH[8] = {
  0b00110, 0b01001, 0b01001, 0b00110,
  0b00000, 0b00000, 0b00000, 0b00000
};

struct WeatherReadings {
  float    vccMv;
  float    lm35TempC;
  float    dhtTempC;
  float    dhtHumPct;
  bool     dhtValid;
  float    dewPointC;
  float    heatIndexC;
  uint16_t ldrAdc;
  float    ldrLux;
  uint8_t  ldrBrightPct;
  const char* ldrLabel;
  uint16_t irAdc;
  uint16_t irNorm5vAdc;
  float    irCurrentUa;
  float    irIrradianceWm2;
  bool     irSaturated;
  const char* irLabel;
};

struct UnpackedRecord {
  uint16_t lm35DeciC;  // 0..1022 => -10.0..+92.2 C; 1023 = disabled/NaN
  uint8_t  dhtRhPct;   // 0..100%; 127 = invalid/NaN
  uint8_t  dhtTempC;   // 0..62 C; 63 = invalid/NaN
  uint16_t ldrAdc;     // 0..1023
  uint16_t irNormAdc;  // 0..1023 normalized to 5000 mV full scale
  bool     irSat;      // true if saturated during interval
  uint16_t vccMv;      // 4500..5250 mV in 50 mV steps
};

WeatherReadings currentData;

uint16_t logIntervalSec     = DEFAULT_LOG_INTERVAL_SEC;
uint8_t  ringOldestSlot     = 0;
uint8_t  ringNextSlot       = 0;
uint8_t  ringValidCount     = 0;
uint8_t  ringActiveGen      = 1;

unsigned long lastScreenSwitchMs = 0;
unsigned long lastSensorSampleMs = 0;
bool lastBtnState                = HIGH;
bool stableBtnState              = HIGH;
unsigned long lastDebounceMs     = 0;

char cmdBuf[32];
uint8_t cmdLen = 0;

// ---------------- CRC-16/CCITT ----------------------
uint16_t crc16Update(uint16_t crc, uint8_t data) {
  crc ^= (uint16_t)data << 8;
  for (uint8_t i = 0; i < 8; i++) {
    if (crc & 0x8000U) crc = (uint16_t)((crc << 1) ^ 0x1021U);
    else               crc = (uint16_t)(crc << 1);
  }
  return crc;
}

uint16_t crc16Bytes(const uint8_t* buf, size_t len) {
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0; i < len; i++) {
    crc = crc16Update(crc, buf[i]);
  }
  return crc;
}

uint16_t crc16String(const char* s) {
  uint16_t crc = 0xFFFFU;
  while (*s) {
    crc = crc16Update(crc, (uint8_t)(*s));
    s++;
  }
  return crc;
}

// ---------------- .NOINIT LOGGER STATE HELPERS ------
uint16_t computeLogStateCrc(const NoInitLoggerState& st) {
  const uint8_t* raw = (const uint8_t*)&st;
  size_t payloadLen = sizeof(NoInitLoggerState) - sizeof(uint16_t);
  return crc16Bytes(raw, payloadLen);
}

void sealLogState() {
  logState.magic = LOG_MAGIC;
  logState.crc16 = computeLogStateCrc(logState);
}

void resetLogState() {
  memset(&logState, 0, sizeof(logState));
  sealLogState();
}

bool isLogStateValid() {
  if (logState.magic != LOG_MAGIC) return false;
  if (logState.crc16 != computeLogStateCrc(logState)) return false;
  if (logState.elapsedSec > 7200U || logState.subCount > 3600U) return false;
  return true;
}

uint16_t activeTargetWindowSec() {
  // Commit Record #1 after 10 s stabilization when EEPROM is empty, then use logIntervalSec
  if (ringValidCount == 0U) {
    return (logIntervalSec < INITIAL_WARMUP_SEC) ? logIntervalSec : INITIAL_WARMUP_SEC;
  }
  return logIntervalSec;
}

uint16_t secondsUntilNextCommit() {
  uint16_t target = activeTargetWindowSec();
  return (logState.elapsedSec < target) ? (uint16_t)(target - logState.elapsedSec) : 0U;
}

// ---------------- EEPROM WEAR-LEVELED STORAGE -------

void writeConfigToEeprom(uint16_t intervalSec) {
  uint8_t raw[16];
  memset(raw, 0, sizeof(raw));
  raw[0] = (uint8_t)(CFG_MAGIC & 0xFFU);
  raw[1] = (uint8_t)((CFG_MAGIC >> 8) & 0xFFU);
  raw[2] = (uint8_t)((CFG_MAGIC >> 16) & 0xFFU);
  raw[3] = (uint8_t)((CFG_MAGIC >> 24) & 0xFFU);
  raw[4] = (uint8_t)(intervalSec & 0xFFU);
  raw[5] = (uint8_t)((intervalSec >> 8) & 0xFFU);

  uint16_t crc = crc16Bytes(raw, 14);
  raw[14] = (uint8_t)(crc & 0xFFU);
  raw[15] = (uint8_t)((crc >> 8) & 0xFFU);

  for (uint8_t i = 0; i < 16; i++) {
    EEPROM.update(EEPROM_CFG_ADDR + i, raw[i]);
  }
}

bool loadConfigFromEeprom() {
  uint8_t raw[16];
  for (uint8_t i = 0; i < 16; i++) raw[i] = EEPROM.read(EEPROM_CFG_ADDR + i);

  uint32_t magic = (uint32_t)raw[0] |
                   ((uint32_t)raw[1] << 8) |
                   ((uint32_t)raw[2] << 16) |
                   ((uint32_t)raw[3] << 24);
  if (magic != CFG_MAGIC) return false;

  uint16_t crc = crc16Bytes(raw, 14);
  uint16_t storedCrc = (uint16_t)raw[14] | ((uint16_t)raw[15] << 8);
  if (crc != storedCrc) return false;

  uint16_t iv = (uint16_t)raw[4] | ((uint16_t)raw[5] << 8);
  if (iv < 10U || iv > 3600U) return false;
  logIntervalSec = iv;
  return true;
}

uint8_t nextGenTag(uint8_t g) {
  return (g >= 3U) ? 1U : (uint8_t)(g + 1U);
}

void clearEepromRing() {
  for (uint8_t i = 0; i < MAX_RECORDS; i++) {
    EEPROM.update(EEPROM_RING_ADDR + (uint16_t)i * RECORD_SIZE_BYTES + 6U, SLOT_EMPTY_TAG);
  }
  ringOldestSlot = 0;
  ringNextSlot   = 0;
  ringValidCount = 0;
  ringActiveGen  = 1;
}

void scanEepromRing() {
  uint8_t tags[MAX_RECORDS];
  uint8_t validSlots = 0;
  for (uint8_t i = 0; i < MAX_RECORDS; i++) {
    uint8_t t = EEPROM.read(EEPROM_RING_ADDR + (uint16_t)i * RECORD_SIZE_BYTES + 6U);
    if (t >= 1U && t <= 3U) {
      tags[i] = t;
      validSlots++;
    } else {
      tags[i] = SLOT_EMPTY_TAG;
    }
  }

  if (validSlots == 0U) {
    ringOldestSlot = 0;
    ringNextSlot   = 0;
    ringValidCount = 0;
    ringActiveGen  = 1;
    return;
  }

  if (validSlots < MAX_RECORDS) {
    uint8_t k = 0;
    while (k < MAX_RECORDS && tags[k] != SLOT_EMPTY_TAG) k++;
    ringOldestSlot = 0;
    ringNextSlot   = k % MAX_RECORDS;
    ringValidCount = k;
    ringActiveGen  = (k > 0 && tags[0] >= 1U && tags[0] <= 3U) ? tags[0] : 1U;
    return;
  }

  ringValidCount = MAX_RECORDS;
  for (uint8_t i = 1; i < MAX_RECORDS; i++) {
    if (tags[i] != tags[i - 1]) {
      ringOldestSlot = i;
      ringNextSlot   = i;
      ringActiveGen  = tags[i - 1];
      return;
    }
  }

  ringOldestSlot = 0;
  ringNextSlot   = 0;
  ringActiveGen  = nextGenTag(tags[MAX_RECORDS - 1]);
}

void packRecordBytes(const UnpackedRecord& rec, uint8_t out6[6]) {
  uint8_t vccCode = 0;
  if (rec.vccMv > 4500U) {
    uint16_t diff = rec.vccMv - 4500U;
    uint16_t step = (diff + 25U) / 50U;
    vccCode = (step > 15U) ? 15U : (uint8_t)step;
  }

  uint64_t bits = 0ULL;
  bits |= ((uint64_t)(rec.lm35DeciC & 0x3FFU));
  bits |= ((uint64_t)(rec.dhtRhPct  & 0x7FU))  << 10;
  bits |= ((uint64_t)(rec.dhtTempC  & 0x3FU))  << 17;
  bits |= ((uint64_t)(rec.ldrAdc    & 0x3FFU)) << 23;
  bits |= ((uint64_t)(rec.irNormAdc & 0x3FFU)) << 33;
  bits |= ((uint64_t)(rec.irSat ? 1U : 0U))    << 43;
  bits |= ((uint64_t)(vccCode & 0x0FU))        << 44;

  for (uint8_t b = 0; b < 6; b++) {
    out6[b] = (uint8_t)((bits >> (8U * b)) & 0xFFULL);
  }
}

void unpackRecordBytes(const uint8_t in6[6], UnpackedRecord& rec) {
  uint64_t bits = 0ULL;
  for (uint8_t b = 0; b < 6; b++) {
    bits |= ((uint64_t)in6[b]) << (8U * b);
  }
  rec.lm35DeciC = (uint16_t)(bits & 0x3FFULL);
  rec.dhtRhPct  = (uint8_t)((bits >> 10) & 0x7FULL);
  rec.dhtTempC  = (uint8_t)((bits >> 17) & 0x3FULL);
  rec.ldrAdc    = (uint16_t)((bits >> 23) & 0x3FFULL);
  rec.irNormAdc = (uint16_t)((bits >> 33) & 0x3FFULL);
  rec.irSat     = (((bits >> 43) & 0x01ULL) != 0ULL);
  uint8_t vccCode = (uint8_t)((bits >> 44) & 0x0FULL);
  rec.vccMv     = (uint16_t)(4500U + (uint16_t)vccCode * 50U);
}

void accumulateSubSample(uint16_t dtSec) {
  logState.elapsedSec = (uint16_t)(logState.elapsedSec + dtSec);
  logState.subCount++;
  logState.sumVccMv += currentData.vccMv;
#if USE_LM35
  logState.sumLm35C += currentData.lm35TempC;
#endif
  if (currentData.dhtValid) {
    logState.dhtValidCount++;
    logState.sumDhtHum  += currentData.dhtHumPct;
    logState.sumDhtTemp += currentData.dhtTempC;
  }
  logState.sumLdrAdc    += currentData.ldrAdc;
  logState.sumIrNormAdc += currentData.irNorm5vAdc;
  if (currentData.irSaturated) logState.anyIrSat = 1U;
  sealLogState();
}

void commitWindowToEeprom() {
  if (logState.subCount == 0U) {
    accumulateSubSample(0U);
  }

  UnpackedRecord rec;
  float meanVcc = logState.sumVccMv / (float)logState.subCount;
  if (meanVcc < 4500.0f) meanVcc = 4500.0f;
  if (meanVcc > 5250.0f) meanVcc = 5250.0f;
  rec.vccMv = (uint16_t)(meanVcc + 0.5f);

#if USE_LM35
  float meanLm35 = logState.sumLm35C / (float)logState.subCount;
  float shifted = (meanLm35 + 10.0f) * 10.0f;
  if (shifted < 0.0f)    shifted = 0.0f;
  if (shifted > 1022.0f) shifted = 1022.0f;
  rec.lm35DeciC = (uint16_t)(shifted + 0.5f);
#else
  rec.lm35DeciC = 1023U;
#endif

  if (logState.dhtValidCount > 0U) {
    float meanRh = logState.sumDhtHum / (float)logState.dhtValidCount;
    float meanDt = logState.sumDhtTemp / (float)logState.dhtValidCount;
    if (meanRh < 0.0f)   meanRh = 0.0f;
    if (meanRh > 100.0f) meanRh = 100.0f;
    if (meanDt < 0.0f)   meanDt = 0.0f;
    if (meanDt > 62.0f)  meanDt = 62.0f;
    rec.dhtRhPct = (uint8_t)(meanRh + 0.5f);
    rec.dhtTempC = (uint8_t)(meanDt + 0.5f);
  } else {
    rec.dhtRhPct = 127U;
    rec.dhtTempC = 63U;
  }

  rec.ldrAdc    = (uint16_t)((logState.sumLdrAdc + (logState.subCount / 2U)) / logState.subCount);
  rec.irNormAdc = (uint16_t)((logState.sumIrNormAdc + (logState.subCount / 2U)) / logState.subCount);
  if (rec.ldrAdc > 1023U)    rec.ldrAdc = 1023U;
  if (rec.irNormAdc > 1023U) rec.irNormAdc = 1023U;
  rec.irSat = (logState.anyIrSat != 0U);

  uint8_t packed[6];
  packRecordBytes(rec, packed);

  uint16_t baseAddr = EEPROM_RING_ADDR + (uint16_t)ringNextSlot * RECORD_SIZE_BYTES;
  EEPROM.update(baseAddr + 6U, SLOT_EMPTY_TAG);
  for (uint8_t b = 0; b < 6U; b++) {
    EEPROM.update(baseAddr + b, packed[b]);
  }
  EEPROM.update(baseAddr + 6U, ringActiveGen);

  if (ringValidCount < MAX_RECORDS) {
    ringValidCount++;
    ringNextSlot++;
    if (ringNextSlot >= MAX_RECORDS) {
      ringNextSlot  = 0;
      ringActiveGen = nextGenTag(ringActiveGen);
    }
  } else {
    ringNextSlot++;
    if (ringNextSlot >= MAX_RECORDS) {
      ringNextSlot  = 0;
      ringActiveGen = nextGenTag(ringActiveGen);
    }
    ringOldestSlot = ringNextSlot;
  }

  resetLogState();
}

// ---------------- SENSOR & LCD FUNCTIONS ------------

void setScreenIndex(uint8_t idx) {
  navState.screenIndex = idx % NUM_SCREENS;
  navState.magic       = NAV_MAGIC;
  navState.checksum    = (uint8_t)(navState.screenIndex ^ 0xA5U);
}

float readSupplyMillivolts() {
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC)) {}
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC)) {}
  uint16_t adc = ADC;
  if (adc == 0) return 5000.0f;
  float mv = 1125300.0f / (float)adc;
  if (mv < 3800.0f || mv > 5600.0f) return 5000.0f;
  return mv;
#else
  return 5000.0f;
#endif
}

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

void sampleAllSensors(bool accumulateWindow, uint16_t dtSec) {
  currentData.vccMv = readSupplyMillivolts();

#if USE_LM35
  uint16_t lmAdc = readAnalogAveraged(PIN_LM35, 16);
  float lmMv = ((float)lmAdc * currentData.vccMv) / 1023.0f;
  currentData.lm35TempC = lmMv / 10.0f;
#else
  currentData.lm35TempC = NAN;
#endif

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

  uint16_t ldrAdc = readAnalogAveraged(PIN_LDR, 8);
  currentData.ldrAdc = ldrAdc;
  currentData.ldrBrightPct = (uint8_t)(((uint32_t)ldrAdc * 100UL + 511UL) / 1023UL);

  if (ldrAdc == 0) {
    currentData.ldrLux = 0.0f;
  } else if (ldrAdc >= 1022) {
    currentData.ldrLux = 99999.0f;
  } else {
    float rLdr = LDR_FIXED_OHMS * ((float)(1023U - ldrAdc) / (float)ldrAdc);
    float lux  = 10.0f * pow(LDR_R10_OHMS / rLdr, 1.0f / LDR_GAMMA);
    if (lux > 99999.0f) lux = 99999.0f;
    if (lux < 0.0f)     lux = 0.0f;
    currentData.ldrLux = lux;
  }
  currentData.ldrLabel = classifyVisibleLight(currentData.ldrLux);

  uint16_t irAdc = readAnalogAveraged(PIN_IR, 8);
  currentData.irAdc = irAdc;
  float irMv = ((float)irAdc * currentData.vccMv) / 1023.0f;
  currentData.irSaturated = (irMv >= (currentData.vccMv - IR_SAT_HEADROOM_MV));

  float normF = (irMv * 1023.0f) / 5000.0f;
  if (normF < 0.0f)    normF = 0.0f;
  if (normF > 1023.0f) normF = 1023.0f;
  currentData.irNorm5vAdc = (uint16_t)(normF + 0.5f);

  float irMa = irMv / IR_LOAD_OHMS;
  currentData.irCurrentUa = irMa * 1000.0f;
  currentData.irIrradianceWm2 = (irMa / IR_RESP_MA_PER_MW_CM2) * 10.0f;
  currentData.irLabel = classifyIrLevel(currentData.irIrradianceWm2, currentData.irSaturated);

  if (accumulateWindow) {
    accumulateSubSample(dtSec);
  }
}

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
  uint8_t viewId = logicalScreen + 1;
#else
  uint8_t viewId = logicalScreen;
#endif

  switch (viewId) {
    case 0: {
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

    case 3: {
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

    default: {
      // Screen 5: Non-Volatile Data Logger Status + Live Ticking Countdown
      uint16_t remSec = secondsUntilNextCommit();
      snprintf(row0, sizeof(row0), "Log:%3u/%3u recs", ringValidCount, MAX_RECORDS);
      snprintf(row1, sizeof(row1), "Nxt:%4us    %u/%u", remSec, badgeNum, NUM_SCREENS);
      break;
    }
  }

  printLcdRow(0, row0);
  printLcdRow(1, row1);
}

// ---------------- SERIAL COMMAND INTERFACE ----------

void sendStatusLine(const char* prefix) {
  uint16_t remSec = secondsUntilNextCommit();
  Serial.print(prefix);
  Serial.print(F(",fw=2.1,records="));
  Serial.print(ringValidCount);
  Serial.print(F(",capacity="));
  Serial.print(MAX_RECORDS);
  Serial.print(F(",interval_s="));
  Serial.print(logIntervalSec);
  Serial.print(F(",next_commit_s="));
  Serial.print(remSec);
  Serial.print(F(",age_s="));
  Serial.print((ringValidCount > 0U) ? logState.elapsedSec : 0U);
  Serial.print(F(",lm35="));
  Serial.print(USE_LM35);
  Serial.print(F(",vcc_mv="));
  Serial.println((int)(currentData.vccMv + 0.5f));
}

void dumpEepromRecords() {
  Serial.println(F("#BEGIN_DUMP"));
  Serial.print(F("#META,fw=2.1,records="));
  Serial.print(ringValidCount);
  Serial.print(F(",capacity="));
  Serial.print(MAX_RECORDS);
  Serial.print(F(",interval_s="));
  Serial.print(logIntervalSec);
  Serial.print(F(",age_s="));
  Serial.print((ringValidCount > 0U) ? logState.elapsedSec : 0U);
  Serial.print(F(",lm35_enabled="));
  Serial.print(USE_LM35);
  Serial.println(F(",ldr_fixed_ohms=10000,ldr_r10_ohms=15000,ldr_gamma=0.65,ir_load_ohms=10000,ir_resp=1.00"));
  Serial.println(F("#COLS,seq_idx,temp_lm35_c,dht_rh_pct,temp_dht_c,ldr_adc_raw,ir_adc_5v_norm,ir_sat,vcc_mv,row_crc16"));

  uint16_t streamCrc = 0xFFFFU;
  char payload[64];
  char lmStr[10];
  char rhStr[8];
  char dtStr[8];

  for (uint8_t idx = 0; idx < ringValidCount; idx++) {
    uint8_t slot = (uint8_t)((ringOldestSlot + idx) % MAX_RECORDS);
    uint16_t baseAddr = EEPROM_RING_ADDR + (uint16_t)slot * RECORD_SIZE_BYTES;
    uint8_t raw[6];
    for (uint8_t b = 0; b < 6U; b++) raw[b] = EEPROM.read(baseAddr + b);

    UnpackedRecord rec;
    unpackRecordBytes(raw, rec);

    if (rec.lm35DeciC >= 1023U) {
      strcpy(lmStr, "NA");
    } else {
      float tLm = ((float)rec.lm35DeciC / 10.0f) - 10.0f;
      dtostrf(tLm, 0, 1, lmStr);
    }

    if (rec.dhtRhPct >= 127U || rec.dhtTempC >= 63U) {
      strcpy(rhStr, "NA");
      strcpy(dtStr, "NA");
    } else {
      snprintf(rhStr, sizeof(rhStr), "%u", rec.dhtRhPct);
      snprintf(dtStr, sizeof(dtStr), "%u", rec.dhtTempC);
    }

    snprintf(payload, sizeof(payload), "%u,%s,%s,%s,%u,%u,%u,%u",
             idx, lmStr, rhStr, dtStr,
             rec.ldrAdc, rec.irNormAdc,
             rec.irSat ? 1U : 0U, rec.vccMv);

    uint16_t rowCrc = crc16String(payload);
    for (const char* p = payload; *p; p++) {
      streamCrc = crc16Update(streamCrc, (uint8_t)(*p));
    }

    char crcHex[8];
    snprintf(crcHex, sizeof(crcHex), ",%04X", rowCrc);
    Serial.print(payload);
    Serial.println(crcHex);
  }

  char endLine[44];
  snprintf(endLine, sizeof(endLine), "#END_DUMP,records=%u,stream_crc16=%04X",
           ringValidCount, streamCrc);
  Serial.println(endLine);
}

void handleSerialCommand(const char* cmd) {
  if (strcmp(cmd, "STATUS") == 0) {
    sendStatusLine("#STATUS");
  } else if (strcmp(cmd, "DUMP") == 0) {
    dumpEepromRecords();
  } else if (strcmp(cmd, "CLEAR") == 0) {
    clearEepromRing();
    resetLogState();
    printLcdRow(0, "MEMORY CLEARED! ");
    printLcdRow(1, "Log:  0/144 recs");
    Serial.println(F("#CLEARED,records=0,capacity=144"));
  } else if (strcmp(cmd, "COMMIT_NOW") == 0) {
    sampleAllSensors(true, 0U);
    commitWindowToEeprom();
    renderCurrentScreen();
    Serial.print(F("#COMMITTED,records="));
    Serial.print(ringValidCount);
    Serial.print(F(",capacity="));
    Serial.println(MAX_RECORDS);
  } else if (strncmp(cmd, "INTERVAL ", 9) == 0) {
    long sec = atol(cmd + 9);
    if (sec >= 10L && sec <= 3600L) {
      logIntervalSec = (uint16_t)sec;
      writeConfigToEeprom(logIntervalSec);
      clearEepromRing();
      resetLogState();
      renderCurrentScreen();
      Serial.print(F("#INTERVAL_SET,interval_s="));
      Serial.print(logIntervalSec);
      Serial.println(F(",records=0"));
    } else {
      Serial.println(F("#ERR,msg=INTERVAL_RANGE_10_TO_3600"));
    }
  } else if (strcmp(cmd, "HELP") == 0) {
    Serial.println(F("#COMMANDS: STATUS | DUMP | CLEAR | COMMIT_NOW | INTERVAL <10..3600>"));
  } else if (cmd[0] != '\0') {
    Serial.print(F("#ERR,unknown_cmd="));
    Serial.println(cmd);
  }
}

void pollSerialInput() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleSerialCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1U) {
      if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
      cmdBuf[cmdLen++] = c;
    }
  }
}

// ---------------- ARDUINO ENTRY POINTS --------------

void setup() {
  bool warmResetSkip = (navState.magic == NAV_MAGIC) &&
                       (navState.checksum == (uint8_t)(navState.screenIndex ^ 0xA5U)) &&
                       (navState.screenIndex < NUM_SCREENS);

  if (warmResetSkip) {
    setScreenIndex(navState.screenIndex + 1);
  } else {
    setScreenIndex(0);
  }

  pinMode(PIN_SKIP_BTN, INPUT_PULLUP);
  Serial.begin(SERIAL_BAUD);

  if (!loadConfigFromEeprom()) {
    logIntervalSec = DEFAULT_LOG_INTERVAL_SEC;
    writeConfigToEeprom(logIntervalSec);
    clearEepromRing();
  }
  scanEepromRing();

  // Preserve ongoing timer & accumulated sub-samples across RESET button presses and USB DTR resets!
  if (!isLogStateValid()) {
    resetLogState();
  }

  lcd.begin(16, 2);
  lcd.createChar(1, DEGREE_GLYPH);
  dht.begin();

  if (!warmResetSkip) {
    printLcdRow(0, "METEO LOGGER v21");
    char sub[17];
    snprintf(sub, sizeof(sub), "Stored:%3u/144  ", ringValidCount);
    printLcdRow(1, sub);
    delay(1000);
  }

  // Sample sensors for immediate display without double-advancing elapsedSec on warm reset
  sampleAllSensors(logState.subCount == 0U, 0U);
  renderCurrentScreen();

  unsigned long now  = millis();
  lastScreenSwitchMs = now;
  lastSensorSampleMs = now;

  sendStatusLine("#READY");
}

void loop() {
  pollSerialInput();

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
        lastScreenSwitchMs = now;
      }
    }
  }
  lastBtnState = reading;

  // 2. Anti-aliased 2-second sensor sub-sampling & reset-proof timer advance
  if ((now - lastSensorSampleMs) >= SENSOR_SAMPLE_MS) {
    uint16_t stepSec = (uint16_t)((now - lastSensorSampleMs) / 1000UL);
    if (stepSec == 0U) stepSec = 2U;
    lastSensorSampleMs = now;

    sampleAllSensors(true, stepSec);

    // 3. Commit to non-volatile EEPROM when target window completes
    //    (10 s initial baseline commit when buffer is empty, then uniform logIntervalSec)
    if (logState.elapsedSec >= activeTargetWindowSec()) {
      commitWindowToEeprom();
    }
    renderCurrentScreen();
  }

  // 4. Automatic 10-second LCD screen rotation
  if ((now - lastScreenSwitchMs) >= SCREEN_INTERVAL_MS) {
    lastScreenSwitchMs = now;
    setScreenIndex(navState.screenIndex + 1);
    renderCurrentScreen();
  }
}
