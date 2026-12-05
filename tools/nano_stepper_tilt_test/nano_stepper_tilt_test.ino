// Nano: ULN2003 IN1..IN4 on D2..D5, tilt PWM on D10 (OC1B).
// 9600 baud: S+341:6 finite step, C+:6 / C-:6 continuous (ms per half-step), K renew,
// B stop rotation, P1500 direct tilt, R1500 ramped tilt, H stop tilt, X stop all, ? identify.
constexpr byte stepPins[] = {2, 3, 4, 5};
constexpr byte tiltPin = 10;
constexpr byte halfSteps[] = {1, 3, 2, 6, 4, 12, 8, 9};
constexpr byte defaultStepIntervalMs = 6;
constexpr unsigned long runLeaseMs = 1500;
constexpr unsigned long servoFrameMs = 20;
constexpr unsigned long holdLeaseMs = 1800;

char input[20];
byte used = 0;
bool overflow = false;

byte phase = 0;
int direction = 0;
bool continuous = false;
unsigned int stepsLeft = 0;
unsigned long stepIntervalUs = defaultStepIntervalMs * 1000UL;
long traveled = 0;
unsigned long nextStep = 0, stepStatusAt = 0, leaseStarted = 0;

bool servoActive = false, tiltHoldRequested = false, tiltHeld = false;
unsigned long tiltLeaseAt = 0;
int lastTilt = 0, tiltTarget = 1500, tiltStart = 0;
unsigned long tiltStarted = 0, tiltTime = 0, nextServoFrame = 0, tiltStatusAt = 0;

void setCoils(byte mask) {
  for (byte i = 0; i < sizeof(stepPins); ++i) {
    digitalWrite(stepPins[i], mask & (1 << i) ? HIGH : LOW);
  }
}

void reportBase(const __FlashStringHelper *label) {
  Serial.print(label);
  Serial.println(traveled);
}

void finishBase(const __FlashStringHelper *label) {
  direction = 0;
  setCoils(0);
  reportBase(label);
}

void stopTilt() {
  TCCR1A &= ~_BV(COM1B1);
  digitalWrite(tiltPin, LOW);
  servoActive = tiltHeld = tiltHoldRequested = false;
}

void cancelTilt() {
  stopTilt();
  lastTilt = 0;
  Serial.println(F("TILT_STOP"));
}

void setup() {
  for (byte pin : stepPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  digitalWrite(tiltPin, LOW);
  pinMode(tiltPin, OUTPUT);
  // Fast PWM mode 14. At 16 MHz and prescaler 8, one count is 0.5 us.
  TCCR1A = _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
  ICR1 = F_CPU / 8UL / 50 - 1;
  TCNT1 = 0;
  Serial.begin(9600);
  Serial.println(F("STEPPER_TILT 3"));
}

void beginBase(int sign, bool keepRunning, unsigned int count, byte intervalMs) {
  direction = sign;
  continuous = keepRunning;
  stepsLeft = count;
  stepIntervalUs = intervalMs * 1000UL;
  traveled = 0;
  nextStep = micros();
  stepStatusAt = leaseStarted = millis();
  Serial.println(F("START STEP"));
}

void beginTilt(int target, bool ramp, bool hold) {
  tiltHoldRequested = hold;
  tiltHeld = false;
  tiltLeaseAt = millis();
  tiltTarget = target;
  tiltStart = ramp ? lastTilt : target;
  tiltTime = ramp && tiltStart != tiltTarget ? 350 + 2UL * abs(tiltTarget - tiltStart) : 0;
  tiltStarted = nextServoFrame = tiltStatusAt = millis();
  OCR1B = tiltStart * (F_CPU / 8UL / 1000000UL);
  TCCR1A |= _BV(COM1B1);
  servoActive = true;
  Serial.println(F("START TILT"));
}

void processLine() {
  if (overflow) {
    Serial.println(F("ERROR INPUT"));
    return;
  }
  input[used] = '\0';
  if (strcmp(input, "?") == 0) {
    Serial.println(F("STEPPER_TILT 3"));
    return;
  }
  if (strcmp(input, "?C") == 0) {
    Serial.println(F("SCAN_HOLD 1"));
    return;
  }
  if (strcmp(input, "J") == 0) {
    if (tiltHoldRequested || tiltHeld) tiltLeaseAt = millis();
    return;
  }
  if (strcmp(input, "X") == 0) {
    if (direction) finishBase(F("BASE_STOP "));
    if (servoActive || tiltHeld) cancelTilt();
    Serial.println(F("STOPPED"));
    return;
  }
  if (strcmp(input, "B") == 0) {
    if (direction) finishBase(F("BASE_STOP "));
    else Serial.println(F("BASE_IDLE"));
    return;
  }
  if (strcmp(input, "H") == 0) {
    if (servoActive || tiltHeld) cancelTilt();
    else Serial.println(F("TILT_IDLE"));
    return;
  }
  if (strcmp(input, "K") == 0) {
    if (direction && continuous) leaseStarted = millis();
    return;
  }
  byte intervalMs = defaultStepIntervalMs;
  if (input[0] == 'S' || input[0] == 'C') {
    char *separator = strchr(input, ':');
    if (separator) {
      *separator = '\0';
      const char *speed = separator + 1;
      const size_t length = strlen(speed);
      const int value = length == 1 || length == 2 ? atoi(speed) : 0;
      if (strspn(speed, "0123456789") != length || value < 4 || value > 16) {
        Serial.println(F("ERROR STEP"));
        return;
      }
      intervalMs = value;
    }
  }
  if (strcmp(input, "C+") == 0 || strcmp(input, "C-") == 0) {
    if (direction) Serial.println(F("ERROR STEP"));
    else beginBase(input[1] == '+' ? 1 : -1, true, 0, intervalMs);
    return;
  }

  const char command = input[0];
  if (command != 'S' && command != 'P' && command != 'R' && command != 'L') {
    Serial.println(F("ERROR INPUT"));
    return;
  }
  const char *digits = input + 1;
  if (*digits == '+' || *digits == '-') ++digits;
  const size_t length = strlen(digits);
  if (!length || length > 4 || strspn(digits, "0123456789") != length) {
    Serial.println(command == 'S' ? F("ERROR STEP") : F("ERROR TILT"));
    return;
  }
  const int value = atoi(input + 1);
  if (command == 'S') {
    if (direction || value == 0 || value < -4096 || value > 4096) {
      Serial.println(F("ERROR STEP"));
    } else {
      beginBase(value > 0 ? 1 : -1, false, abs(value), intervalMs);
    }
  } else if (servoActive || value < 500 || value > 2300 || (command == 'R' && !lastTilt)) {
    Serial.println(F("ERROR TILT"));
  } else {
    beginTilt(value, command == 'R' || (command == 'L' && lastTilt), command == 'L');
  }
}

void tickStepper() {
  if (!direction) return;
  const unsigned long now = millis();
  if (continuous && now - leaseStarted >= runLeaseMs) {
    finishBase(F("BASE_TIMEOUT "));
    return;
  }
  if ((long)(micros() - nextStep) < 0) return;
  if (!continuous && !stepsLeft) {
    finishBase(F("DONE STEP "));
    return;
  }
  phase = (phase + direction + 8) % 8;
  setCoils(halfSteps[phase]);
  traveled += direction;
  if (!continuous) --stepsLeft;
  nextStep = micros() + stepIntervalUs;
  if (now - stepStatusAt >= 250) {
    stepStatusAt = now;
    reportBase(F("STEP_AT "));
  }
}

void tickServo() {
  const unsigned long now = millis();
  if ((tiltHoldRequested || tiltHeld) && now - tiltLeaseAt >= holdLeaseMs) {
    stopTilt();
    lastTilt = 0;
    Serial.println(F("HOLD_TIMEOUT"));
    return;
  }
  if (!servoActive) return;
  const unsigned long elapsed = now - tiltStarted;
  if (elapsed >= tiltTime + (tiltTime ? 450 : 900)) {
    if (tiltHoldRequested) {
      servoActive = tiltHoldRequested = false;
      tiltHeld = true;
    } else {
      stopTilt();
    }
    lastTilt = tiltTarget;
    Serial.print(F("DONE TILT "));
    Serial.println(lastTilt);
    return;
  }
  if ((long)(now - nextServoFrame) < 0) return;
  nextServoFrame = now + servoFrameMs;
  int pulse = tiltTarget;
  if (elapsed < tiltTime) {
    const float t = (float)elapsed / tiltTime;
    const float blend = t * t * (3.0f - 2.0f * t);
    pulse = tiltStart + (int)((tiltTarget - tiltStart) * blend);
  }
  OCR1B = pulse * (F_CPU / 8UL / 1000000UL);
  if (now - tiltStatusAt >= 150) {
    tiltStatusAt = now;
    Serial.print(F("TILT_AT "));
    Serial.println(pulse);
  }
}

void loop() {
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\n') {
      processLine();
      used = 0;
      overflow = false;
    } else if (c != '\r') {
      if (used < sizeof(input) - 1) input[used++] = c;
      else overflow = true;
    }
  }
  tickStepper();
  tickServo();
}
