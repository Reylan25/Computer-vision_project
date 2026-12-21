// Exercise the actual sketch with a controllable clock and four simulated motors.
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <string>

unsigned long clockMs;
unsigned long millis() { return clockMs; }
const int OUTPUT = 1;
int pins[14];
void pinMode(int, int) {}
void digitalWrite(int pin, int value) { pins[pin] = value; }
void analogWrite(int pin, int value) { pins[pin] = value; }
struct {
  char incoming = 0;
  std::string replies;
  void begin(int) {}
  int available() { return incoming != 0; }
  char read() { char c = incoming; incoming = 0; return c; }
  void write(char value) { replies += value; }
} Serial;

#include "../arduino/robot/robot.ino"

void step(unsigned long ms, char command = 0, std::string expected = "") {
  clockMs += ms;
  Serial.incoming = command;
  Serial.replies.clear();
  loop();
  assert(Serial.replies == expected);
}

void motor(int en, int in1, int in2, int power) {
  assert(pins[en] == abs(power));
  assert(pins[in1] == (power > 0));
  assert(pins[in2] == (power < 0));
}

void motors(int left, int right) {
  // Each rear motor must receive the same polarity as its front counterpart.
  motor(5, 3, 2, left);
  motor(6, 4, 7, left);
  motor(9, 8, 10, right);
  motor(11, 12, 13, right);
}

void maintainContact(unsigned long ms) {
  while (ms > 150) {
    step(150, 'H');
    ms -= 150;
  }
  step(ms, 'H');
}

void handshake(const char* status = "I") {
  step(0, '?', status);
  motors(0, 0);
  step(0, 'V', "V");
  motors(0, 0);
}

void forward() {
  step(0, 'F', "F");
  motors(START_PWM, START_PWM);
  maintainContact(START_BOOST_MS);
  motors(START_PWM, START_PWM);
  maintainContact(TAPER_MS / 2);
  motors((START_PWM + LEFT_PWM + 1) / 2, (START_PWM + RIGHT_PWM + 1) / 2);
  maintainContact(TAPER_MS - TAPER_MS / 2);
  motors(LEFT_PWM, RIGHT_PWM);
  step(50, 'F', "F");  // Repeated F cannot retrigger the boost.
  motors(LEFT_PWM, RIGHT_PWM);
}

void turn(char direction, int sign, const char* done) {
  const unsigned long duration = direction == 'L' ? LEFT_MS : RIGHT_MS;
  const int edge = sign * TURN_EDGE_PWM;
  const int peak = sign * TURN_PEAK_PWM;
  const int mid = (edge + peak) / 2;
  step(0, 'B', "B");
  motors(0, 0);
  step(500);
  motors(0, 0);
  step(0, direction, std::string(1, direction));
  motors(0, 0);
  maintainContact(SETTLE_MS - 1);
  motors(0, 0);
  step(1);
  // Only the forward side runs initially. Neither turn starts in reverse.
  for (unsigned long t = 0; t < TURN_RAMP_MS; ++t) {
    const int power = ramp(TURN_EDGE_PWM, TURN_PEAK_PWM, t, TURN_RAMP_MS);
    const int reverse = t < FORWARD_LEAD_MS ? 0 : -power;
    if (direction == 'L') motors(reverse, power);
    else motors(power, reverse);
    step(1, 'H');
  }
  motors(peak, -peak);
  unsigned long plateau = duration - 2 * TURN_RAMP_MS;
  while (plateau >= 200) {
    step(200, 'H');
    motors(peak, -peak);
    plateau -= 200;
  }
  step(plateau + TURN_RAMP_MS / 2, 'H');
  motors(mid, -mid);
  step(TURN_RAMP_MS / 2 - 1);
  motors(edge, -edge);
  step(1);
  motors(0, 0);
  step(COAST_MS - 1, 'H');
  motors(0, 0);
  step(1, 0, done);
  motors(0, 0);
  maintainContact(600);  // Stay stationary while the Pi checks a fresh frame.
  motors(0, 0);
  forward();
}

void courseTests() {
  step(0, '?', "I");
  step(0, 'F', "!");  // Old client without V cannot arm this controller.
  motors(0, 0);
  handshake();
  assert(ramp(95, 115, 75, 300) == 98);
  assert(ramp(95, 115, 225, 300) == 112);
  forward();
  // Hold cruise well past the startup taper with only heartbeats from the Pi.
  for (int i = 0; i < 10; ++i) {
    step(150, 'H');
    motors(LEFT_PWM, RIGHT_PWM);
  }
  // The D5/D6 channels reverse for a left pivot and run forward for a right pivot.
  turn('L', -1, "l");
  turn('R', 1, "r");
  step(0, 'L', "!");  // No pivot directly from forward.
  motors(0, 0);
  handshake();
  step(0, 'L', "L");
  maintainContact(SETTLE_MS);
  maintainContact(TURN_RAMP_MS);
  motors(-TURN_PEAK_PWM, TURN_PEAK_PWM);
  step(500, 0, "!");
  motors(0, 0);
  handshake();
  step(0, 'F', "F");
  step(20, 'B', "B");
  motors(0, 0);
  step(0, 'S', "S");
  step(0, 'R', "!");
  motors(0, 0);
  handshake("S");
  step(0, 'T', "!");
  motors(0, 0);
  handshake("S");
  step(0, 'F', "F");
  step(0, 'X');
  motors(0, 0);
}

void timedDrive() {
  handshake();
  step(0, 'T', "T");
  motors(START_PWM, START_PWM);
  maintainContact(TEST_FORWARD_MS - 1);
  motors(LEFT_PWM, RIGHT_PWM);
  step(1, 0, "t");
  motors(0, 0);
  step(10, 'F');
  motors(0, 0);
  handshake();
  step(0, 'T', "T");
  step(500, 'H', "!");
  motors(0, 0);
}

int main() {
  setup();
  step(0, 'F');  // No handshake.
  motors(0, 0);
  courseTests();
  timedDrive();
  handshake();
  step(0, 'F', "F");
  step(500, 0, "!");  // Stop on a lost heartbeat, even during startup.
  motors(0, 0);
  handshake();
  step(0, 'L', "L");
  maintainContact(SETTLE_MS);
  maintainContact(LEFT_MS);
  maintainContact(COAST_MS - 1);
  step(1, 0, "l");
  assert(cooling);
  step(500, 'H', "!");  // A late heartbeat cannot resume forward.
  motors(0, 0);
  handshake();
  step(0, 'L', "L");
  maintainContact(SETTLE_MS);
  motors(0, TURN_EDGE_PWM);
  step(500, 0, "!");  // Loss of contact while turning must cut power.
  motors(0, 0);
  step(1000);
  motors(0, 0);
  handshake();
  step(0, 'R', "R");
  maintainContact(SETTLE_MS);
  motors(TURN_EDGE_PWM, 0);
  step(20, 'S', "S");  // Stop during the lead must cancel both sides.
  maintainContact(TURN_RAMP_MS);
  motors(0, 0);
  step(0, 'F', "F");
  step(0, 'B', "B");
  step(0, 'R', "R");
  maintainContact(SETTLE_MS);
  step(TURN_RAMP_MS / 2, 'H');
  const int mid = (TURN_EDGE_PWM + TURN_PEAK_PWM) / 2;
  motors(mid, -mid);
  step(1, 'S', "S");
  motors(0, 0);
  step(1000, 'L', "!");
  motors(0, 0);
  mode = 'I';
  setup();
  handshake("S");
  step(0, 'F', "F");
  motors(START_PWM, START_PWM);
  assert(EEPROM.read(STOP_ADDR) == 0xff);
  step(100, 'N', "N");  // Emergency stop interrupts the startup boost.
  motors(0, 0);
  assert(EEPROM.read(LEGACY_NO_ENTRY_ADDR) == 0xff && EEPROM.read(STOP_ADDR) == 0);
  for (char c : std::string("FLRHPB")) step(0, c);
  motors(0, 0);
  step(0, 'X');
  handshake("S");  // Restart the controller without resetting the Uno.
  step(0, 'R', "!");
  motors(0, 0);
  handshake("S");
  forward();

  step(0, 'S', "S");  // Pi confirmation sequence.
  step(0, 'N', "N");
  step(0, 'F');
  motors(0, 0);
  setup();
  step(0, 'F');
  handshake("S");
  motors(0, 0);
  forward();
  assert(EEPROM.read(STOP_ADDR) == 0xff);
  setup();
  handshake();

  // Migrate an old lock, including interrupted writes at either address.
  EEPROM.cells[LEGACY_NO_ENTRY_ADDR] = 0;
  for (int address : {STOP_ADDR, LEGACY_NO_ENTRY_ADDR}) {
    EEPROM.failedAddress = address;
    setup();
    assert(EEPROM.read(LEGACY_NO_ENTRY_ADDR) == 0);
    step(0, '?', "N");
    step(0, 'F');
    motors(0, 0);
  }
  EEPROM.failedAddress = -1;
  setup();
  assert(EEPROM.read(LEGACY_NO_ENTRY_ADDR) == 0xff && EEPROM.read(STOP_ADDR) == 0);
  handshake("S");
  motors(0, 0);
  forward();

  EEPROM.failedAddress = STOP_ADDR;
  step(0, 'N', "!");
  step(0, '?', "N");
  step(0, 'F');
  motors(0, 0);
  EEPROM.failedAddress = -1;
  EEPROM.cells[LEGACY_NO_ENTRY_ADDR] = 0x42;
  setup();
  assert(EEPROM.read(LEGACY_NO_ENTRY_ADDR) == 0x42);
  step(0, '?', "N");
  step(0, 'F');
  motors(0, 0);
}
