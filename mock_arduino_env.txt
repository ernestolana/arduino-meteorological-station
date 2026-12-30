// Host C++17 certification harness for weather_station.ino
// Simulates ATmega328P ADC, millis(), GPIO, LiquidCrystal 16x2 buffer, DHT11,
// cold power-on vs warm RESET button presses, D2 skip button, and extreme inputs.

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

// Mock Arduino constants & types
using byte = uint8_t;
#define HIGH 1
#define LOW 0
#define INPUT_PULLUP 2
#define A0 14
#define A1 15
#define A2 16
#define DHT11 11
#define F(x) (x)

static unsigned long mockMillis = 0;
static uint16_t mockAdcValues[32] = {0};
static int mockDigitalValues[32] = {HIGH};
static float mockDhtHum = 62.0f;
static float mockDhtTemp = 23.0f;

unsigned long millis() { return mockMillis; }
void delay(unsigned long ms) { mockMillis += ms; }
void delayMicroseconds(unsigned int) {}
void pinMode(uint8_t, uint8_t) {}
int digitalRead(uint8_t pin) { return mockDigitalValues[pin]; }
int analogRead(uint8_t pin) { return mockAdcValues[pin]; }

// AVR dtostrf implementation matching avr-libc exact width/precision behavior
char* dtostrf(double val, signed char width, unsigned char prec, char* sout) {
  char fmt[20];
  std::snprintf(fmt, sizeof(fmt), "%%%d.%df", (int)width, (int)prec);
  std::snprintf(sout, 32, fmt, val);
  return sout;
}

struct MockSerial {
  void begin(long) {}
  void print(const char*) {}
  void print(int) {}
  void print(unsigned int) {}
  void print(float, int = 2) {}
  void println(const char*) {}
} Serial;

class LiquidCrystal {
public:
  char display[2][17];
  uint8_t curCol = 0, curRow = 0;
  LiquidCrystal(uint8_t, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t) {
    std::memset(display, ' ', sizeof(display));
    display[0][16] = '\0';
    display[1][16] = '\0';
  }
  void begin(uint8_t cols, uint8_t rows) {
    assert(cols == 16 && rows == 2);
  }
  void createChar(uint8_t slot, byte*) {
    assert(slot == 1); // Must not be 0 so C strings aren't null-terminated early
  }
  void setCursor(uint8_t col, uint8_t row) {
    assert(col < 16 && row < 2);
    curCol = col;
    curRow = row;
  }
  void print(const char* s) {
    size_t len = std::strlen(s);
    // Strict certification check: never overflow 16 columns!
    assert(curCol + len <= 16);
    for (size_t i = 0; i < len; i++) {
      display[curRow][curCol + i] = s[i];
    }
    display[curRow][16] = '\0';
  }
};

class DHT {
public:
  DHT(uint8_t, uint8_t) {}
  void begin() {}
  float readHumidity() { return mockDhtHum; }
  float readTemperature() { return mockDhtTemp; }
  float computeHeatIndex(float t, float rh, bool) {
    return t + 0.05f * (rh - 50.0f);
  }
};

// Provide mock Arduino.h / LiquidCrystal.h / DHT.h via preprocessor guard
// We compile a stripped-include copy or provide dummy headers in intermediate/
