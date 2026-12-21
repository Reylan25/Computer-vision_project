// Arduino UNO + two L298N drivers (four DC motor channels).
#include <EEPROM.h>

// Pin mapping follows the existing circuit connections.
const uint8_t FRONT_LEFT_EN  = 5;   // Front driver ENA
const uint8_t FRONT_LEFT_IN1 = 3;   // Front driver IN1
const uint8_t FRONT_LEFT_IN2 = 2;   // Front driver IN2
const uint8_t FRONT_RIGHT_EN  = 9;  // Front driver ENB
const uint8_t FRONT_RIGHT_IN1 = 8;  // Front driver IN3
const uint8_t FRONT_RIGHT_IN2 = 10; // Front driver IN4

const uint8_t REAR_LEFT_EN  = 6;    // Rear driver ENA
const uint8_t REAR_LEFT_IN1 = 4;    // Rear driver IN1
const uint8_t REAR_LEFT_IN2 = 7;    // Rear driver IN2
const uint8_t REAR_RIGHT_EN  = 11;  // Rear driver ENB
const uint8_t REAR_RIGHT_IN1 = 12;  // Rear driver IN3
const uint8_t REAR_RIGHT_IN2 = 13;  // Rear driver IN4

// Motor polarity for this chassis. With logical forward, each tire's top
// should travel toward the front. Change only the wheels that run backwards.
constexpr bool REVERSE_FRONT_LEFT = false;
constexpr bool REVERSE_REAR_LEFT = false;
constexpr bool REVERSE_FRONT_RIGHT = false;
constexpr bool REVERSE_REAR_RIGHT = false;

// One drive calibration. Tune wheel power and pivot duration independently.
constexpr uint8_t START_PWM = 116, LEFT_PWM = 92, RIGHT_PWM = 92;
constexpr unsigned long START_BOOST_MS = 100, TAPER_MS = 220;
constexpr uint8_t TURN_EDGE_PWM = 95, TURN_PEAK_PWM = 115;
constexpr unsigned long LEFT_MS = 900, RIGHT_MS = 900, TURN_RAMP_MS = 220;
// Let the forward side start first to reduce backward motion at pivot onset.
constexpr unsigned long FORWARD_LEAD_MS = 80;
// B already stopped the wheels for two more camera observations.
constexpr unsigned long SETTLE_MS = 80, COAST_MS = 100, COOLDOWN_MS = 500;
constexpr unsigned long TEST_FORWARD_MS = 1000, FAILSAFE_MS = 500;
static_assert(LEFT_PWM > 0 && RIGHT_PWM > 0 && START_PWM >= LEFT_PWM &&
              START_PWM >= RIGHT_PWM && TAPER_MS > 0, "Check forward power");
static_assert(TURN_EDGE_PWM > 0 && TURN_PEAK_PWM >= TURN_EDGE_PWM && TURN_RAMP_MS > 0 &&
              FORWARD_LEAD_MS <= TURN_RAMP_MS &&
              LEFT_MS >= 2 * TURN_RAMP_MS && RIGHT_MS >= 2 * TURN_RAMP_MS &&
              SETTLE_MS + LEFT_MS + COAST_MS < 4800 && SETTLE_MS + RIGHT_MS + COAST_MS < 4800,
              "Check pivot timing");

// Older firmware stored permanent No Entry stops at address 0.
const int LEGACY_NO_ENTRY_ADDR = 0;
const int STOP_ADDR = 1;
char mode = 'I';  // B confirming, T timed drive, D stopped for a fresh view after pivot
bool connected = false, ready = false;
enum TurnPhase { SETTLING, PIVOTING, COASTING };
TurnPhase turnPhase = SETTLING;
bool cooling = false;
unsigned long lastContact, phaseStart, completedAt;

void setMotor(uint8_t en, uint8_t in1, uint8_t in2, int speed) {
  digitalWrite(in1, speed > 0);
  digitalWrite(in2, speed < 0);
  analogWrite(en, abs(speed));
}

void drive(int l, int r) {                             // -255..255 per side
  // The loop also services serial while ramping. Only rewrite changed outputs.
  static int previousLeft = 256, previousRight = 256;
  if (l == previousLeft && r == previousRight) return;
  previousLeft = l;
  previousRight = r;
  setMotor(FRONT_LEFT_EN, FRONT_LEFT_IN1, FRONT_LEFT_IN2, REVERSE_FRONT_LEFT ? -l : l);
  setMotor(REAR_LEFT_EN, REAR_LEFT_IN1, REAR_LEFT_IN2, REVERSE_REAR_LEFT ? -l : l);
  setMotor(FRONT_RIGHT_EN, FRONT_RIGHT_IN1, FRONT_RIGHT_IN2, REVERSE_FRONT_RIGHT ? -r : r);
  setMotor(REAR_RIGHT_EN, REAR_RIGHT_IN1, REAR_RIGHT_IN2, REVERSE_REAR_RIGHT ? -r : r);
}

int ramp(int start, int target, unsigned long elapsed, unsigned long duration) {
  if (elapsed >= duration) return target;
  // Smoothstep with nonnegative endpoints, using 32-bit Uno arithmetic.
  unsigned long t = 256UL * elapsed / duration;
  unsigned long weight = t * t * (768UL - 2 * t);  // 0..2^24
  return start + (((target - start) * weight + (1UL << 23)) >> 24);
}

bool saveStop() {
  EEPROM.update(STOP_ADDR, 0);
  return EEPROM.read(STOP_ADDR) == 0;
}

char startupMode() {
  const uint8_t legacy = EEPROM.read(LEGACY_NO_ENTRY_ADDR);
  if (legacy == 0xFF) return EEPROM.read(STOP_ADDR) == 0xFF ? 'I' : 'S';

  // Verify Hinto before erasing a known old lock, even if power is interrupted.
  if (legacy != 0 || !saveStop()) return 'N';
  EEPROM.update(LEGACY_NO_ENTRY_ADDR, 0xFF);
  return EEPROM.read(LEGACY_NO_ENTRY_ADDR) == 0xFF ? 'S' : 'N';
}

void setup() {
  Serial.begin(115200);
  pinMode(FRONT_LEFT_IN1, OUTPUT); pinMode(FRONT_LEFT_IN2, OUTPUT);
  pinMode(FRONT_RIGHT_IN1, OUTPUT); pinMode(FRONT_RIGHT_IN2, OUTPUT);
  pinMode(REAR_LEFT_IN1, OUTPUT); pinMode(REAR_LEFT_IN2, OUTPUT);
  pinMode(REAR_RIGHT_IN1, OUTPUT); pinMode(REAR_RIGHT_IN2, OUTPUT);
  pinMode(FRONT_LEFT_EN, OUTPUT); pinMode(FRONT_RIGHT_EN, OUTPUT);
  pinMode(REAR_LEFT_EN, OUTPUT); pinMode(REAR_RIGHT_EN, OUTPUT);
  drive(0, 0);
  connected = ready = false;
  mode = startupMode();
}

void disconnectRobot() {
  drive(0, 0);
  connected = ready = false;
  if (mode != 'N' && mode != 'S') mode = 'I';
}

void fault() {
  disconnectRobot();
  Serial.write('!');
}

void handleCommand(char c) {
  if (c == '?' || c == 'X') {
    disconnectRobot();
    if (c == '?') {
      connected = true;
      Serial.write(mode);
    }
    return;
  }
  if (mode == 'N') return;
  if (c == 'S' || c == 'N') {
    drive(0, 0);
    mode = 'S';
    if (!saveStop()) {
      mode = 'N';
      fault();
      return;
    }
    // No Entry ends this run. Only a new handshake followed by F can resume.
    if (c == 'N') disconnectRobot();
    Serial.write(c);
    return;
  }
  if (!connected) return;
  // Both ends must agree on fresh-frame resumption before accepting motion.
  if (!ready) {
    if (c != 'V') { fault(); return; }
    ready = true;
    Serial.write('V');
    return;
  }
  lastContact = millis();
  if (c == 'H') return;  // Heartbeats never command motion or restart a phase.

  if (c == 'B' && mode == 'F') {
    drive(0, 0);
    mode = 'B';
    Serial.write('B');
  } else if (c == 'T' && mode == 'I') {
    phaseStart = millis();
    mode = 'T';
    Serial.write('T');
  } else if (c == 'F' && mode != 'L' && mode != 'R' && mode != 'T') {
    if (mode == 'S') {
      EEPROM.update(STOP_ADDR, 0xFF);
      if (EEPROM.read(STOP_ADDR) != 0xFF) {
        fault();
        return;
      }
    }
    if (mode != 'F') {
      phaseStart = millis();
      mode = 'F';
    }
    Serial.write('F');
  } else if ((c == 'L' || c == 'R') && (mode == 'B' || mode == 'I') && !cooling) {
    drive(0, 0);
    mode = c;
    turnPhase = SETTLING;
    phaseStart = millis();
    Serial.write(c);  // Accepted; the motors are stationary.
  } else {
    fault();
  }
}

void loop() {
  unsigned long now = millis();
  if (cooling && now - completedAt >= COOLDOWN_MS) cooling = false;
  // Check before accepting a late heartbeat. A fault requires a new handshake.
  if ((mode == 'F' || mode == 'L' || mode == 'R' || mode == 'D' || mode == 'T') &&
      now - lastContact >= FAILSAFE_MS) fault();
  while (Serial.available()) handleCommand(Serial.read());

  now = millis();
  unsigned long elapsed = now - phaseStart;
  if (mode == 'F' || mode == 'T') {
    if (mode == 'T' && elapsed >= TEST_FORWARD_MS) {
      disconnectRobot();
      Serial.write('t');
      return;
    }
    // Break static friction once per start. Count down the ramp to keep the
    // interpolation unsigned, and keep servicing stops and the watchdog.
    unsigned long end = START_BOOST_MS + TAPER_MS;
    unsigned long remaining = elapsed < end ? end - elapsed : 0;
    drive(ramp(LEFT_PWM, START_PWM, remaining, TAPER_MS),
          ramp(RIGHT_PWM, START_PWM, remaining, TAPER_MS));
    return;
  }
  if (mode != 'L' && mode != 'R') return;

  if (turnPhase == SETTLING) {
    if (elapsed < SETTLE_MS) return;
    turnPhase = PIVOTING;
    phaseStart = now;
    elapsed = 0;
  }
  if (turnPhase == PIVOTING) {
    unsigned long duration = mode == 'L' ? LEFT_MS : RIGHT_MS;
    if (elapsed < duration) {
      // Mirror the initial acceleration as the pivot approaches its end.
      unsigned long remaining = duration - elapsed;
      int power = ramp(TURN_EDGE_PWM, TURN_PEAK_PWM,
                       elapsed < remaining ? elapsed : remaining, TURN_RAMP_MS);
      // The Pi maps the requested direction to a channel command exactly once.
      int reverse = elapsed < FORWARD_LEAD_MS ? 0 : -power;
      if (mode == 'L') drive(reverse, power);
      else drive(power, reverse);
      return;
    }
    drive(0, 0);
    turnPhase = COASTING;
    phaseStart = now;
  } else if (elapsed >= COAST_MS) {
    completedAt = now;
    cooling = true;
    Serial.write(mode == 'L' ? 'l' : 'r');  // Direction-specific completion.
    mode = 'D';  // Remain stopped until the Pi acknowledges by sending F.
  }
}
