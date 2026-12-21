// Run the maintenance sketch against simulated pins, clock, serial and EEPROM.
#include <cassert>
#include <cstdint>
#include <string>

const int LOW = 0, OUTPUT = 1;
bool outputs[14];
void digitalWrite(int pin, int value) { assert(value == LOW && pin >= 2 && pin <= 13); }
void pinMode(int pin, int mode) { assert(mode == OUTPUT); outputs[pin] = true; }
unsigned long clockMs;
unsigned long millis() { return clockMs; }
#define F(text) text
struct {
  int incoming = -1;
  std::string last;
  void begin(int baud) { assert(baud == 115200); }
  int available() { return incoming != -1; }
  int read() { int c = incoming; incoming = -1; return c; }
  void println(const char* text) { last = text; }
} Serial;

#include "../arduino/reset_no_entry/reset_no_entry.ino"

void boot(uint8_t lock, uint8_t hinto) {
  Serial.incoming = -1;
  EEPROM.cells[0] = lock;
  EEPROM.cells[1] = hinto;
  setup();
  for (int i = 2; i <= 13; ++i) assert(outputs[i]);
  assert(EEPROM.cells[0] == lock && EEPROM.cells[1] == hinto);
}

void send(const std::string& text) {
  for (char c : text) {
    Serial.incoming = c;
    loop();
  }
}

int main() {
  for (uint8_t hinto : {0, 0xFF, 0x42}) {
    for (const char* end : {"\n", "\r", "\r\n"}) {
      boot(0, hinto);
      send("CLEAR NO ENTRY");
      assert(EEPROM.cells[0] == 0);
      send(end);
      assert(!waiting && EEPROM.cells[0] == 0xFF && EEPROM.cells[1] == hinto);
      assert(Serial.last.find("No Entry cleared") == 0);
    }
  }
  for (const char* invalid : {"?", "F", "\n", "CLEAR NO\n", "CLEAR NO ENTRY extra\n"}) {
    boot(0, 0);
    send(invalid);
    send("CLEAR NO ENTRY\n");
    assert(!waiting && EEPROM.cells[0] == 0 && EEPROM.cells[1] == 0);
  }
  boot(0, 0);
  send("CLEAR NO ENTRY");
  clockMs += 60000;
  send("\n");
  assert(!waiting && EEPROM.cells[0] == 0);
  for (uint8_t lock : {0xFF, 0x42}) {
    boot(lock, 0);
    send("CLEAR NO ENTRY\n");
    assert(!waiting && EEPROM.cells[0] == lock && EEPROM.cells[1] == 0);
  }
}
