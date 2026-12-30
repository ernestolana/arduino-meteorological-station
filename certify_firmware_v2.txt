#include "mock_arduino_env.hpp"
#include <fstream>
#include "../weather_station/weather_station.ino"

static std::string cleanGlyph(const char* row) {
  std::string out(row);
  assert(out.size() == 16);
  for (char& c : out) if (c == '\x01') c = '*';
  return out;
}

int main() {
  for (int i = 0; i < 32; i++) mockDigitalValues[i] = HIGH;

  mockAdcValues[A0] = 48;  // ~23.5 C
  mockAdcValues[A1] = 931; // ~633 lx (91% CLOUDY)
  mockAdcValues[A2] = 583; // ~2.85 W/m^2 (HIGH)
  mockDhtHum  = 58.0f;
  mockDhtTemp = 25.0f;

  // 1. Cold Power-On Boot with blank 0xFF EEPROM
  navState.magic = 0;
  setup();
  assert(logIntervalSec == 300U);
  assert(ringValidCount == 0U);
  Serial.takeOutput();

  // 2. Test all 5 LCD screens for strict 16-column alignment
  for (uint8_t s = 0; s < NUM_SCREENS; s++) {
    setScreenIndex(s);
    renderCurrentScreen();
    std::cout << "[Screen " << (int)s + 1 << "/" << (int)NUM_SCREENS << "] "
              << "[" << cleanGlyph(lcd.display[0]) << "] / "
              << "[" << cleanGlyph(lcd.display[1]) << "]\n";
  }

  // 3. Test wear-leveled circular wrap across 320 consecutive 5-minute intervals
  //    (More than 2 full wraps of the 144-record buffer!)
  for (int step = 0; step < 320; step++) {
    // Vary temperature smoothly from 10.0 C to 41.9 C so we can verify exact FIFO ordering!
    float targetTempC = 10.0f + 0.1f * (float)step;
    mockAdcValues[A0] = (uint16_t)std::lround((targetTempC * 10.0f / 5000.0f) * 1023.0f);
    mockDhtHum = (float)(30 + (step % 60));
    // Run 3 sub-samples of 2s each, then advance to 300s commit
    for (int sub = 0; sub < 3; sub++) {
      mockMillis += 2000;
      loop();
    }
    mockMillis += 294000;
    loop();
  }
  assert(ringValidCount == 144U);

  // Verify zero EEPROM write hotspot on config header bytes [0..15] (each written <= 1 time!)
  for (int addr = 0; addr < 16; addr++) {
    assert(EEPROM.writeCount[addr] <= 1U);
  }

  // 4. Simulate complete POWER LOSS (unplugging wall adapter & plugging into laptop!)
  //    Wipe volatile RAM pointers & .noinit state, keeping ONLY non-volatile EEPROM.mem[]
  ringOldestSlot = 99;
  ringNextSlot   = 99;
  ringValidCount = 0;
  navState.magic = 0xDEADBEEFUL;
  setup(); // Simulates USB DTR reset upon plugging into laptop!
  assert(ringValidCount == 144U);
  Serial.takeOutput();

  // 5. Issue DUMP command and export real dump output to intermediate/sample_dump.txt
  //    for end-to-end Python downloader verification!
  Serial.feedCommand("DUMP");
  pollSerialInput();
  std::string dumpText = Serial.takeOutput();
  assert(dumpText.find("#BEGIN_DUMP") != std::string::npos);
  assert(dumpText.find("#END_DUMP,records=144,") != std::string::npos);

  std::ofstream out("/tmp/sample_dump.txt");
  out << dumpText;
  out.close();

  // 6. Issue CLEAR command and verify EEPROM wipes to 0 records across reboot
  Serial.feedCommand("CLEAR");
  pollSerialInput();
  std::string clearResp = Serial.takeOutput();
  assert(clearResp.find("#CLEARED,records=0,capacity=144") != std::string::npos);
  assert(ringValidCount == 0U);

  setup(); // Reboot again to prove cleared EEPROM stays at 0 records
  assert(ringValidCount == 0U);

  std::cout << "ALL v2.0 EEPROM, RING-WRAP, POWER-LOSS & SERIAL ASSERTIONS PASSED!\n";
  return 0;
}
