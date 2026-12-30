// Host C++17 certification harness for weather_station.ino v2.0
// Simulates ATmega328P ADC, millis(), GPIO, 1024-byte EEPROM, bidirectional Serial,
// LiquidCrystal 16x2 buffer, DHT11, power-loss persistence, and ring wrap-around.

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>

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
static float mockDhtHum = 58.0f;
static float mockDhtTemp = 25.0f;

unsigned long millis() { return mockMillis; }
void delay(unsigned long ms) { mockMillis += ms; }
void delayMicroseconds(unsigned int) {}
void pinMode(uint8_t, uint8_t) {}
int digitalRead(uint8_t pin) { return mockDigitalValues[pin]; }
int analogRead(uint8_t pin) { return mockAdcValues[pin]; }

char* dtostrf(double val, signed char width, unsigned char prec, char* sout) {
  char fmt[20];
  std::snprintf(fmt, sizeof(fmt), "%%%d.%df", (int)width, (int)prec);
  std::snprintf(sout, 32, fmt, val);
  return sout;
}

class EEPROMClass {
public:
  uint8_t mem[1024];
  uint32_t writeCount[1024];
  EEPROMClass() {
    std::memset(mem, 0xFF, sizeof(mem));
    std::memset(writeCount, 0, sizeof(writeCount));
  }
  uint8_t read(int idx) {
    assert(idx >= 0 && idx < 1024);
    return mem[idx];
  }
  void update(int idx, uint8_t val) {
    assert(idx >= 0 && idx < 1024);
    if (mem[idx] != val) {
      mem[idx] = val;
      writeCount[idx]++;
    }
  }
} EEPROM;

struct MockSerial {
  std::string rxBuffer;
  size_t rxPos = 0;
  std::ostringstream txStream;

  void begin(long) {}
  void feedCommand(const std::string& cmd) {
    rxBuffer += cmd + "\n";
  }
  int available() {
    return (int)(rxBuffer.size() - rxPos);
  }
  int read() {
    if (rxPos >= rxBuffer.size()) return -1;
    int c = (unsigned char)rxBuffer[rxPos++];
    if (rxPos == rxBuffer.size()) {
      rxBuffer.clear();
      rxPos = 0;
    }
    return c;
  }
  std::string takeOutput() {
    std::string s = txStream.str();
    txStream.str("");
    txStream.clear();
    return s;
  }
  void print(const char* s) { txStream << s; }
  void print(int v) { txStream << v; }
  void print(unsigned int v) { txStream << v; }
  void print(long v) { txStream << v; }
  void print(unsigned long v) { txStream << v; }
  void print(float v, int prec = 2) {
    char b[32];
    std::snprintf(b, sizeof(b), "%.*f", prec, v);
    txStream << b;
  }
  void println(const char* s) { txStream << s << "\n"; }
  void println(int v) { txStream << v << "\n"; }
  void println(unsigned int v) { txStream << v << "\n"; }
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
  void begin(uint8_t cols, uint8_t rows) { assert(cols == 16 && rows == 2); }
  void createChar(uint8_t slot, byte*) { assert(slot == 1); }
  void setCursor(uint8_t col, uint8_t row) {
    assert(col < 16 && row < 2);
    curCol = col;
    curRow = row;
  }
  void print(const char* s) {
    size_t len = std::strlen(s);
    assert(curCol + len <= 16);
    for (size_t i = 0; i < len; i++) display[curRow][curCol + i] = s[i];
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
