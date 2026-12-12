/*
 * Delivery Gripper — v2
 * ---------------------
 * Carries a payload in a servo gripper and releases it when the HC-SR04
 * ultrasonic sensor sees that the robot has arrived at "point B".
 *
 * Wiring (Arduino Uno):
 *   HC-SR04  VCC -> 5V    GND -> GND    TRIG -> D9    ECHO -> D10
 *   Servo    VCC -> 5V    GND -> GND    SIGNAL -> D6
 *   Status LED: on-board LED (D13), no wiring needed.
 *
 * What is better than v1:
 *   - Non-blocking main loop (millis() based, no delay()).
 *   - pulseIn() has a timeout, so a missing echo can no longer freeze
 *     the board for a full second.
 *   - Rolling median filter rejects single bad readings.
 *   - Arrival must be confirmed by several consecutive readings, so one
 *     noisy reading can't drop the payload too early.
 *   - Hysteresis + clear-time before re-arming, so the gripper doesn't
 *     chatter open/closed around the threshold.
 *   - Smooth servo motion instead of slamming between angles.
 *   - Status LED patterns and a serial command interface.
 *
 * Serial commands (9600 baud, send one character):
 *   d  force a drop now          r  re-arm (close gripper, start carrying)
 *   s  print a status line       h  help
 */

#include <Servo.h>

// ---------------- Pins ----------------
const int TRIG_PIN  = 9;
const int ECHO_PIN  = 10;
const int SERVO_PIN = 6;
const int LED_PIN   = 13;

// ---------------- Tuning ----------------
const int  ARRIVAL_CM         = 10;   // closer than this = "arrived at point B"
const int  REARM_CM           = 20;   // farther than this = path is clear again
const int  CONFIRM_READINGS   = 3;    // consecutive close readings needed to drop
const unsigned long REARM_CLEAR_MS = 1500; // must stay clear this long to re-arm
const unsigned long DROP_HOLD_MS   = 1000; // keep gripper open at least this long

const int  CARRY_ANGLE        = 90;   // gripper closed, holding payload
const int  DROP_ANGLE         = 0;    // gripper open, payload released
const int  SERVO_STEP_DEG     = 3;    // degrees per servo update
const unsigned long SERVO_STEP_MS = 15;

const unsigned long PING_INTERVAL_MS = 60;     // HC-SR04 needs >= 60 ms between pings
const unsigned long ECHO_TIMEOUT_US  = 25000UL; // ~4.3 m max range
const int  MAX_RANGE_CM       = 400;
const unsigned long TELEMETRY_MS = 500;

const int  FILTER_SIZE        = 5;    // rolling median window (odd number)
const int  NO_READING         = -1;

// ---------------- State ----------------
enum State { CARRYING, CONFIRMING, DROPPING, DELIVERED };

Servo gripper;

State state = CARRYING;
unsigned long stateSince = 0;

int  samples[FILTER_SIZE];
int  sampleCount = 0;
int  sampleIndex = 0;
int  filteredCm = NO_READING;
int  confirmCount = 0;
unsigned long clearSince = 0;
bool clearTiming = false;
unsigned long deliveries = 0;

int  servoAngle = CARRY_ANGLE;
int  servoTarget = CARRY_ANGLE;

unsigned long lastPing = 0;
unsigned long lastServoStep = 0;
unsigned long lastTelemetry = 0;

// ---------------- Helpers ----------------
const char* stateName(State s) {
  switch (s) {
    case CARRYING:   return "CARRYING";
    case CONFIRMING: return "CONFIRMING";
    case DROPPING:   return "DROPPING";
    case DELIVERED:  return "DELIVERED";
  }
  return "?";
}

void setState(State next, unsigned long now) {
  if (next == state) return;
  Serial.print("[state] ");
  Serial.print(stateName(state));
  Serial.print(" -> ");
  Serial.println(stateName(next));
  state = next;
  stateSince = now;
}

// One ping. Returns distance in cm, or NO_READING if there was no echo.
int pingCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) return NO_READING;   // timed out: nothing in range
  int cm = (int)(duration / 58UL);
  if (cm <= 0 || cm > MAX_RANGE_CM) return NO_READING;
  return cm;
}

// Median of the valid samples in the window (NO_READING if none are valid).
int medianOfSamples() {
  int sorted[FILTER_SIZE];
  int n = 0;
  for (int i = 0; i < sampleCount; i++) {
    if (samples[i] != NO_READING) sorted[n++] = samples[i];
  }
  if (n == 0) return NO_READING;
  // insertion sort — tiny array
  for (int i = 1; i < n; i++) {
    int v = sorted[i];
    int j = i - 1;
    while (j >= 0 && sorted[j] > v) { sorted[j + 1] = sorted[j]; j--; }
    sorted[j + 1] = v;
  }
  return sorted[n / 2];
}

void addSample(int cm) {
  samples[sampleIndex] = cm;
  sampleIndex = (sampleIndex + 1) % FILTER_SIZE;
  if (sampleCount < FILTER_SIZE) sampleCount++;
  filteredCm = medianOfSamples();
}

bool isClose(int cm) { return cm != NO_READING && cm < ARRIVAL_CM; }
bool isClear(int cm) { return cm == NO_READING || cm > REARM_CM; }

void startDrop(unsigned long now) {
  servoTarget = DROP_ANGLE;
  deliveries++;
  setState(DROPPING, now);
}

void rearm(unsigned long now) {
  servoTarget = CARRY_ANGLE;
  confirmCount = 0;
  clearTiming = false;
  setState(CARRYING, now);
}

// ---------------- State machine ----------------
void updateStateMachine(unsigned long now) {
  switch (state) {
    case CARRYING:
      if (isClose(filteredCm)) {
        confirmCount = 1;
        setState(CONFIRMING, now);
        if (confirmCount >= CONFIRM_READINGS) startDrop(now);
      }
      break;

    case CONFIRMING:
      if (isClose(filteredCm)) {
        confirmCount++;
        if (confirmCount >= CONFIRM_READINGS) startDrop(now);
      } else {
        confirmCount = 0;
        setState(CARRYING, now);
      }
      break;

    case DROPPING:
      if (servoAngle == DROP_ANGLE && now - stateSince >= DROP_HOLD_MS) {
        clearTiming = false;
        setState(DELIVERED, now);
      }
      break;

    case DELIVERED:
      if (isClear(filteredCm)) {
        if (!clearTiming) { clearTiming = true; clearSince = now; }
        if (now - clearSince >= REARM_CLEAR_MS) rearm(now);
      } else {
        clearTiming = false;
      }
      break;
  }
}

// ---------------- Outputs ----------------
void updateServo(unsigned long now) {
  if (servoAngle == servoTarget || now - lastServoStep < SERVO_STEP_MS) return;
  lastServoStep = now;
  if (servoAngle < servoTarget) {
    servoAngle = min(servoAngle + SERVO_STEP_DEG, servoTarget);
  } else {
    servoAngle = max(servoAngle - SERVO_STEP_DEG, servoTarget);
  }
  gripper.write(servoAngle);
}

void updateLed(unsigned long now) {
  bool on;
  switch (state) {
    case CARRYING:   on = true; break;                     // solid
    case CONFIRMING: on = (now / 250) % 2 == 0; break;     // slow blink
    case DROPPING:   on = (now / 80) % 2 == 0; break;      // fast blink
    default:         on = (now % 2000) < 100; break;       // short heartbeat
  }
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

void printStatus() {
  Serial.print("state=");
  Serial.print(stateName(state));
  Serial.print(" distance=");
  if (filteredCm == NO_READING) Serial.print("none");
  else Serial.print(filteredCm);
  Serial.print("cm servo=");
  Serial.print(servoAngle);
  Serial.print(" deliveries=");
  Serial.println(deliveries);
}

void handleSerial(unsigned long now) {
  while (Serial.available() > 0) {
    char c = Serial.read();
    switch (c) {
      case 'd': case 'D':
        if (state == CARRYING || state == CONFIRMING) {
          Serial.println("[cmd] forced drop");
          startDrop(now);
        }
        break;
      case 'r': case 'R':
        Serial.println("[cmd] re-arm");
        rearm(now);
        break;
      case 's': case 'S':
        printStatus();
        break;
      case 'h': case 'H': case '?':
        Serial.println("commands: d=drop r=re-arm s=status h=help");
        break;
      default:
        break; // ignore newlines and anything else
    }
  }
}

// ---------------- Arduino entry points ----------------
void setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);

  gripper.attach(SERVO_PIN);
  gripper.write(CARRY_ANGLE);

  Serial.begin(9600);
  Serial.println("Delivery Gripper v2 ready. Send 'h' for help.");
  stateSince = millis();
}

void loop() {
  unsigned long now = millis();

  handleSerial(now);

  if (now - lastPing >= PING_INTERVAL_MS) {
    lastPing = now;
    addSample(pingCm());
    updateStateMachine(now);
  }

  updateServo(now);
  updateLed(now);

  if (now - lastTelemetry >= TELEMETRY_MS) {
    lastTelemetry = now;
    printStatus();
  }
}
