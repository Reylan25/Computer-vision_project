// Maintenance ONLY for the 4WD Uno. Disconnect motor power before uploading.
// This sketch cannot drive. Restore robot/robot.ino before reconnecting power.
#include <EEPROM.h>

const int EMERGENCY_ADDR = 0;
const int STOP_ADDR = 1;
const char CONFIRM[] = "CLEAR NO ENTRY";
const unsigned long WINDOW_MS = 60000;
unsigned long started;
uint8_t matched;
bool waiting;

void setup() {
  // Disable both L298N boards first, then hold all direction inputs low.
  const uint8_t pins[] = {5, 9, 6, 11, 3, 2, 8, 10, 4, 7, 12, 13};
  for (uint8_t pin : pins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  Serial.begin(115200);
  waiting = false;
  matched = 0;
  const uint8_t lock = EEPROM.read(EMERGENCY_ADDR);
  if (lock == 0xFF) {
    Serial.println(F("No Entry already clear. No write."));
  } else if (lock != 0) {
    Serial.println(F("Unexpected EEPROM value. Lock retained. Inspect the board."));
  } else {
    Serial.println(F("Disconnect motor battery. Send CLEAR NO ENTRY with Newline within 60 seconds."));
    started = millis();
    waiting = true;
  }
}

void loop() {
  if (!waiting) return;
  if (millis() - started >= WINDOW_MS) {
    waiting = false;
    Serial.println(F("Expired. No write."));
    return;
  }
  if (!Serial.available()) return;
  const int c = Serial.read();
  if (CONFIRM[matched] != '\0' && c == CONFIRM[matched]) {
    ++matched;
    return;
  }

  // One attempt per boot. Ignore all subsequent input, including the LF of CRLF.
  waiting = false;
  if (CONFIRM[matched] != '\0' || (c != '\n' && c != '\r') ||
      EEPROM.read(EMERGENCY_ADDR) != 0) {
    Serial.println(F("Cancelled. No write."));
    return;
  }
  const uint8_t hinto = EEPROM.read(STOP_ADDR);
  EEPROM.update(EMERGENCY_ADDR, 0xFF);
  if (EEPROM.read(EMERGENCY_ADDR) != 0xFF || EEPROM.read(STOP_ADDR) != hinto) {
    Serial.println(F("Verification failed. Keep motor power disconnected."));
    return;
  }
  Serial.println(F("No Entry cleared. Hinto unchanged. Restore robot.ino before powering motors."));
}
