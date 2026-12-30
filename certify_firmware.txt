#include "mock_arduino_env.hpp"

// Include the exact production sketch (with mock headers in -I path)
#include "../weather_station/weather_station.ino"

static std::string cleanGlyph(const char* row) {
  std::string out(row);
  assert(out.size() == 16);
  for (char& c : out) {
    if (c == '\x01') c = '*'; // visualize custom degree char
  }
  return out;
}

int main() {
  for (int i = 0; i < 32; i++) mockDigitalValues[i] = HIGH;

  // Set realistic Ambato bench conditions:
  // LM35 = 21.5 C -> 215 mV -> ADC = round(215 / 5000 * 1023) = 44
  mockAdcValues[A0] = 44;
  // LDR = ~350 lux indoor desk -> R_LDR ~ 4.46 kOhm -> V = 5 * 10 / 14.46 = 3.46V -> ADC = 708
  mockAdcValues[A1] = 708;
  // LT1893 IR = 12.5 uA indoor -> V = 12.5uA * 10k = 125 mV -> ADC = 26
  mockAdcValues[A2] = 26;
  mockDhtHum = 58.0f;
  mockDhtTemp = 22.0f;

  // 1. Cold Power-On Reset (corrupt/random SRAM)
  navState.magic = 0x12345678UL;
  navState.screenIndex = 99;
  setup();
  assert(navState.screenIndex == 0);
  std::cout << "[Cold Boot -> Screen 1]\n  Row0: [" << cleanGlyph(lcd.display[0])
            << "]\n  Row1: [" << cleanGlyph(lcd.display[1]) << "]\n";

  // 2. Test 10-second automatic transitions across all 4 screens
  for (int step = 1; step <= 4; step++) {
    for (int t = 0; t < 100; t++) {
      mockMillis += 100;
      loop();
    }
    std::cout << "[After " << step * 10 << "s -> Screen " << (int)navState.screenIndex + 1
              << "]\n  Row0: [" << cleanGlyph(lcd.display[0])
              << "]\n  Row1: [" << cleanGlyph(lcd.display[1]) << "]\n";
  }
  assert(navState.screenIndex == 0); // Wrapped cleanly 0->1->2->3->0

  // 3. Test Onboard Arduino RESET Button Skip (.noinit warm reset!)
  setup(); // Simulates pressing onboard RESET button while SRAM is preserved
  assert(navState.screenIndex == 1);
  std::cout << "[Warm RESET Button Press -> Screen " << (int)navState.screenIndex + 1
            << "]\n  Row0: [" << cleanGlyph(lcd.display[0])
            << "]\n  Row1: [" << cleanGlyph(lcd.display[1]) << "]\n";

  // 4. Test Optional Pin D2 Pushbutton Skip + Debounce
  mockDigitalValues[PIN_SKIP_BTN] = LOW;
  mockMillis += 10; loop(); // Within debounce window (no trigger yet)
  assert(navState.screenIndex == 1);
  mockMillis += 60; loop(); // Past 50ms debounce -> advances to screen 2!
  assert(navState.screenIndex == 2);
  mockDigitalValues[PIN_SKIP_BTN] = HIGH;
  mockMillis += 60; loop();
  std::cout << "[Pin D2 Button Skip -> Screen " << (int)navState.screenIndex + 1
            << "]\n  Row0: [" << cleanGlyph(lcd.display[0])
            << "]\n  Row1: [" << cleanGlyph(lcd.display[1]) << "]\n";

  // 5. Stress-test extreme edge cases (0 ADC, 1023 saturation, DHT11 disconnect NaN)
  mockAdcValues[A0] = 205;  // ~100.2 C
  mockAdcValues[A1] = 1022; // Extreme sunlight >10 klx
  mockAdcValues[A2] = 1000; // Saturated IR phototransistor (V > Vcc - 0.35V)
  mockDhtHum = NAN;         // Disconnected DHT11
  mockDhtTemp = NAN;

  sampleAllSensors();
  for (uint8_t s = 0; s < NUM_SCREENS; s++) {
    setScreenIndex(s);
    renderCurrentScreen();
    std::cout << "[Edge Stress Screen " << (int)s + 1 << "]\n  Row0: ["
              << cleanGlyph(lcd.display[0]) << "]\n  Row1: ["
              << cleanGlyph(lcd.display[1]) << "]\n";
  }

  std::cout << "ALL FIRMWARE CERTIFICATION ASSERTIONS PASSED!\n";
  return 0;
}
