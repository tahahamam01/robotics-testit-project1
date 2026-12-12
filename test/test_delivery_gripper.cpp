// Host-side tests for the delivery gripper sketch.
// Build & run:  make -C test
#include "Arduino.h"
#include "Servo.h"

namespace mock {
unsigned long nowMs = 0;
int distanceCm = 100;
int pins[20] = {0};
std::string serialOut;
std::string serialIn;
int servoAngle = -1;
int servoWrites = 0;
}
MockSerial Serial;

#include "../firmware/delivery_gripper/delivery_gripper.ino"

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { \
  std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

// Run the sketch's loop() for `ms` milliseconds in 1 ms steps.
static void run(unsigned long ms) {
  for (unsigned long i = 0; i < ms; i++) { loop(); mock::nowMs++; }
}

static void reset() {
  mock::nowMs = 0; mock::distanceCm = 100; mock::serialOut.clear(); mock::serialIn.clear();
  mock::servoAngle = -1; mock::servoWrites = 0;
  state = CARRYING; stateSince = 0; sampleCount = 0; sampleIndex = 0;
  filteredCm = NO_READING; confirmCount = 0; clearTiming = false; deliveries = 0;
  servoAngle = CARRY_ANGLE; servoTarget = CARRY_ANGLE;
  lastPing = 0; lastServoStep = 0; lastTelemetry = 0;
  setup();
}

static void test_starts_carrying() {
  std::puts("starts in CARRYING with gripper closed");
  reset();
  run(1000);
  CHECK(state == CARRYING);
  CHECK(mock::servoAngle == CARRY_ANGLE);
  CHECK(mock::pins[LED_PIN] == HIGH);
}

static void test_drops_on_arrival() {
  std::puts("drops payload once arrival is confirmed");
  reset();
  run(500);
  mock::distanceCm = 5;
  run(1000);
  CHECK(state == DROPPING || state == DELIVERED);
  run(2000);
  CHECK(state == DELIVERED);
  CHECK(mock::servoAngle == DROP_ANGLE);
  CHECK(deliveries == 1);
}

static void test_ignores_single_spike() {
  std::puts("ignores a single close spike (median filter)");
  reset();
  run(500);
  mock::distanceCm = 3;
  run(PING_INTERVAL_MS);   // exactly one bad reading
  mock::distanceCm = 100;
  run(2000);
  CHECK(state == CARRYING);
  CHECK(deliveries == 0);
  CHECK(mock::servoAngle == CARRY_ANGLE);
}

static void test_no_echo_is_safe() {
  std::puts("no echo (out of range) never triggers a drop");
  reset();
  mock::distanceCm = -1;
  run(3000);
  CHECK(state == CARRYING);
  CHECK(deliveries == 0);
}

static void test_hysteresis_no_rearm_between_thresholds() {
  std::puts("does not re-arm while object is between thresholds");
  reset();
  mock::distanceCm = 5;
  run(3000);
  CHECK(state == DELIVERED);
  mock::distanceCm = 15;   // above ARRIVAL_CM but below REARM_CM
  run(5000);
  CHECK(state == DELIVERED);
  CHECK(mock::servoAngle == DROP_ANGLE);
}

static void test_rearms_after_clear() {
  std::puts("re-arms after the path stays clear");
  reset();
  mock::distanceCm = 5;
  run(3000);
  CHECK(state == DELIVERED);
  mock::distanceCm = 50;
  run(REARM_CLEAR_MS / 2);
  CHECK(state == DELIVERED);   // not yet
  run(REARM_CLEAR_MS + 1000);
  CHECK(state == CARRYING);
  CHECK(mock::servoAngle == CARRY_ANGLE);
}

static void test_servo_moves_smoothly() {
  std::puts("servo moves in small steps");
  reset();
  mock::distanceCm = 5;
  int maxJump = 0, last = CARRY_ANGLE;
  for (int i = 0; i < 3000; i++) {
    loop(); mock::nowMs++;
    if (mock::servoAngle >= 0) { maxJump = std::max(maxJump, std::abs(mock::servoAngle - last)); last = mock::servoAngle; }
  }
  CHECK(maxJump <= SERVO_STEP_DEG);
  CHECK(mock::servoAngle == DROP_ANGLE);
}

static void test_serial_commands() {
  std::puts("serial commands: d drops, r re-arms, s prints status");
  reset();
  run(300);
  mock::serialIn = "d";
  run(2000);
  CHECK(state == DELIVERED);
  CHECK(deliveries == 1);
  mock::serialIn = "r";
  run(1000);
  CHECK(state == CARRYING);
  CHECK(mock::servoAngle == CARRY_ANGLE);
  mock::serialOut.clear();
  mock::serialIn = "s";
  run(1);
  CHECK(mock::serialOut.find("state=CARRYING") != std::string::npos);
}

static void test_median() {
  std::puts("median filter skips missing readings");
  reset();
  addSample(NO_READING); addSample(30); addSample(NO_READING); addSample(10); addSample(20);
  CHECK(filteredCm == 20);
  sampleCount = 0; sampleIndex = 0;
  addSample(NO_READING);
  CHECK(filteredCm == NO_READING);
}

int main() {
  test_starts_carrying();
  test_drops_on_arrival();
  test_ignores_single_spike();
  test_no_echo_is_safe();
  test_hysteresis_no_rearm_between_thresholds();
  test_rearms_after_clear();
  test_servo_moves_smoothly();
  test_serial_commands();
  test_median();
  if (failures) { std::printf("\n%d check(s) failed\n", failures); return 1; }
  std::puts("\nall tests passed");
  return 0;
}
