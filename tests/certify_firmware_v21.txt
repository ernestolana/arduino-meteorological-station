#include "mock_arduino_env.hpp"
#include <fstream>
#include "../weather_station/weather_station.ino"

static std::string cleanGlyph(const char* row) {
  std::string out(row);
  assert(out.size() == 16);
  for (char& c : out) if (c == '\x01') c = '*';
  return out;
}

int main(int argc, char** argv) {
  for (int i = 0; i < 32; i++) mockDigitalValues[i] = HIGH;

  mockAdcValues[A0] = 48;  // ~23.5 C
  mockAdcValues[A1] = 931; // ~633 lx (91% CLOUDY)
  mockAdcValues[A2] = 583; // ~2.85 W/m^2 (HIGH)
  mockDhtHum  = 58.0f;
  mockDhtTemp = 25.0f;

  // Optional live interactive PTY serial daemon mode (--daemon)
  if (argc > 1 && std::string(argv[1]) == "--daemon") {
    navState.magic = 0;
    logState.magic = 0;
    setup();
    // Advance 10 seconds so Record 1/144 is already stored on boot
    for (int i = 0; i < 5; i++) { mockMillis += 2000; loop(); }
    std::cout << Serial.takeOutput() << std::flush;
    std::string line;
    while (std::getline(std::cin, line)) {
      mockMillis += 2000;
      Serial.feedCommand(line);
      loop();
      std::cout << Serial.takeOutput() << std::flush;
    }
    return 0;
  }

  // 1. Cold Power-On Boot with dirty non-0xFF factory garbage in EEPROM
  EEPROM.mem[22] = 1; // Fake stale tag before first format
  navState.magic = 0;
  logState.magic = 0;
  setup();
  assert(logIntervalSec == 300U);
  assert(ringValidCount == 0U); // First-format clearEepromRing() wiped stale garbage!
  Serial.takeOutput();

  // 2. Verify automatic initial baseline record after 10 seconds (5 x 2s sub-samples)!
  for (int i = 0; i < 4; i++) {
    mockMillis += 2000;
    loop();
  }
  assert(ringValidCount == 0U);
  mockMillis += 2000; // t = 10s -> Record 1/144 commits!
  loop();
  assert(ringValidCount == 1U);
  std::cout << "[Auto 10s Baseline Commit] ringValidCount=" << (int)ringValidCount << " OK!\n";

  // 3. Test RESET-STORM IMMUNITY (.noinit timer & accumulator preservation!):
  //    Advance 180s, press RESET button 4 times to cycle screens, advance 60s,
  //    open Serial Monitor (DTR reset) -> verify next_commit_s == 60 (NOT 300!)
  for (int i = 0; i < 90; i++) { mockMillis += 2000; loop(); } // +180s
  assert(logState.elapsedSec == 180U);

  for (int r = 0; r < 4; r++) {
    mockMillis = 0; // Hardware reset zeroes millis()!
    setup();        // Warm reset preserves .noinit logState!
    Serial.takeOutput();
  }
  assert(logState.elapsedSec == 180U);

  for (int i = 0; i < 30; i++) { mockMillis += 2000; loop(); } // +60s => 240s total
  assert(logState.elapsedSec == 240U);

  // Simulate user opening Serial Monitor on COM7 (DTR hardware reset!)
  mockMillis = 0;
  setup();
  std::string readyBanner = Serial.takeOutput();
  std::cout << "[After Reset Storm #READY] " << readyBanner;
  assert(readyBanner.find("records=1,capacity=144,interval_s=300,next_commit_s=60,age_s=240") != std::string::npos);

  // Advance remaining 60s -> Record 2/144 commits right on schedule!
  for (int i = 0; i < 30; i++) { mockMillis += 2000; loop(); }
  assert(ringValidCount == 2U);
  assert(logState.elapsedSec == 0U);

  // 4. Test 5210 mV USB Vcc packing (from user's COM7 board screenshot)
  UnpackedRecord vRec = {334, 58, 25, 931, 583, false, 5210};
  uint8_t p6[6];
  packRecordBytes(vRec, p6);
  UnpackedRecord uRec;
  unpackRecordBytes(p6, uRec);
  assert(uRec.vccMv == 5200U); // Within 10 mV of 5210 mV!

  // 5. Test all 5 LCD screens for strict 16-column alignment
  for (uint8_t s = 0; s < NUM_SCREENS; s++) {
    setScreenIndex(s);
    renderCurrentScreen();
    std::cout << "[Screen " << (int)s + 1 << "/" << (int)NUM_SCREENS << "] "
              << "[" << cleanGlyph(lcd.display[0]) << "] / "
              << "[" << cleanGlyph(lcd.display[1]) << "]\n";
  }

  // 6. Test wear-leveled circular wrap across 320 consecutive 5-minute intervals
  for (int step = 0; step < 320; step++) {
    float targetTempC = 10.0f + 0.1f * (float)step;
    mockAdcValues[A0] = (uint16_t)std::lround((targetTempC * 10.0f / 5000.0f) * 1023.0f);
    mockDhtHum = (float)(30 + (step % 60));
    for (int sub = 0; sub < 150; sub++) {
      mockMillis += 2000;
      loop();
    }
  }
  assert(ringValidCount == 144U);

  for (int addr = 0; addr < 16; addr++) {
    assert(EEPROM.writeCount[addr] <= 1U);
  }

  // 7. Simulate FULL POWER LOSS (unplugging wall adapter & plugging into laptop)
  ringOldestSlot = 99;
  ringNextSlot   = 99;
  ringValidCount = 0;
  navState.magic = 0xDEADBEEFUL;
  logState.magic = 0x12345678UL; // Corrupted cold SRAM!
  mockMillis = 0;
  setup();
  assert(ringValidCount == 144U);
  assert(logState.elapsedSec == 0U);
  Serial.takeOutput();

  Serial.feedCommand("DUMP");
  pollSerialInput();
  std::string dumpText = Serial.takeOutput();
  assert(dumpText.find("#BEGIN_DUMP") != std::string::npos);
  assert(dumpText.find("#END_DUMP,records=144,") != std::string::npos);

  std::ofstream out("/tmp/sample_dump.txt");
  out << dumpText;
  out.close();

  Serial.feedCommand("CLEAR");
  pollSerialInput();
  std::string clearResp = Serial.takeOutput();
  assert(clearResp.find("#CLEARED,records=0,capacity=144") != std::string::npos);
  assert(ringValidCount == 0U);

  std::cout << "ALL v2.1 RESET-STORM, 10s-AUTO-START, EEPROM & SERIAL ASSERTIONS PASSED!\n";
  return 0;
}
