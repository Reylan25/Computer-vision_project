// Stand-in for the Uno EEPROM when compiling firmware_test.cpp on the host.
struct {
  uint8_t cells[2] = {0xff, 0xff};
  uint8_t read(int address) { return cells[address]; }
  int failedAddress = -1;
  void update(int address, uint8_t value) {
    if (address != failedAddress) cells[address] = value;
  }
} EEPROM;
