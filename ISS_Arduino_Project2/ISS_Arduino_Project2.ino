#include <EEPROM.h>
#include "TRSensors.h"

constexpr uint8_t enA = 5, inA1 = A0, inA2 = A1;
constexpr uint8_t enB = 6, inB1 = A2, inB2 = A3;
constexpr uint8_t sensorCount = 5, lostConfirm = 3, reacquireConfirm = 2;
constexpr int setpoint = 2000, reverseMax = 60, crossLevel = 500;
constexpr unsigned long loopMs = 10, startDelayMs = 3000;
constexpr unsigned long spiralMs = 8000, searchExtraMs = 2000;
constexpr float dt = loopMs / 1000.0f, spiralEndRatio = 0.85f;
constexpr float derivativeAlpha = 0.6f, integralLimit = 30.0f, correctionLimit = 120.0f;
constexpr int baseSpeed = 50, pwmMin = 90, spiralSpeed = 60;
constexpr int calibrationAddress = 980;
constexpr uint8_t calibrationKey = 0xC2;

enum Mode : uint8_t { Idle, Waiting, Following, Searching };
Mode mode = Idle;
TRSensors sensors;
unsigned int strength[sensorCount];
float kp = 0.04f, ki = 0.0f, kd = 0.005f;
float integral = 0, derivative = 0, innerPulse = 0;
int previousError = 0, lastSide = 1, steerSign = 1;
bool firstError = true, whiteLine = false;
uint8_t lostCount = 0, foundCount = 0;
unsigned long nextTick = 0, waitStarted = 0, searchStarted = 0;
unsigned long crossStarted = 0;
bool crossing = false;

void channel(uint8_t enable, uint8_t forward, uint8_t reverse, int pwm) {
  analogWrite(enable, 0);
  digitalWrite(forward, pwm > 0);
  digitalWrite(reverse, pwm < 0);
  analogWrite(enable, pwm ? abs(pwm) : 255);
}

void motors(int left, int right) {
  // Swapped channels and both inversions from the supplied sketch.
  channel(enB, inB2, inB1, -left);
  channel(enA, inA1, inA2, -right);
}

int speedToPwm(int speed) {
  if (abs(speed) < 2) return 0;
  int pwm = pwmMin + (long)abs(speed) * (255 - pwmMin) / 255;
  return speed > 0 ? pwm : -pwm;
}

void drive(int left, int right) {
  motors(speedToPwm(constrain(left, -reverseMax, 255)),
         speedToPwm(constrain(right, -reverseMax, 255)));
}

void resetController() {
  integral = derivative = 0;
  firstError = true;
  lostCount = foundCount = 0;
  crossing = false;
}

void stopBot() {
  mode = Idle;
  motors(0, 0);
  resetController();
}

int readError() {
  return sensors.readLine(strength, whiteLine ? 1 : 0) - setpoint;
}

void loadCalibration() {
  unsigned int black[sensorCount] = {166, 139, 228, 121, 195};
  unsigned int white[sensorCount] = {761, 825, 974, 881, 976};
  if (EEPROM.read(calibrationAddress) == calibrationKey) {
    EEPROM.get(calibrationAddress + 1, white);
    EEPROM.get(calibrationAddress + 1 + sizeof(white), black);
  }
  for (uint8_t i = 0; i < sensorCount; ++i) {
    sensors.calibratedMin[i] = black[i];
    sensors.calibratedMax[i] = white[i];
  }
}

void calibrate() {
  unsigned int low[sensorCount] = {1023, 1023, 1023, 1023, 1023};
  unsigned int high[sensorCount] = {};
  Serial.println(F("Sweep black and white under all five sensors for 8 seconds."));
  unsigned long started = millis();
  while (millis() - started < 8000) {
    unsigned int raw[sensorCount];
    sensors.AnalogRead(raw);
    for (uint8_t i = 0; i < sensorCount; ++i) {
      low[i] = min(low[i], raw[i]);
      high[i] = max(high[i], raw[i]);
    }
    delay(10);
  }
  for (uint8_t i = 0; i < sensorCount; ++i) {
    if (high[i] - low[i] < 100) {
      Serial.println(F("Calibration rejected: insufficient contrast."));
      return;
    }
  }
  for (uint8_t i = 0; i < sensorCount; ++i) {
    sensors.calibratedMin[i] = low[i];
    sensors.calibratedMax[i] = high[i];
  }
  Serial.println(F("Trial calibration updated in RAM."));
}

void printReadings() {
  int error = readError();
  unsigned int raw[sensorCount];
  sensors.AnalogRead(raw);
  for (uint8_t i = 0; i < sensorCount; ++i) {
    Serial.print(raw[i]);
    Serial.print('/');
    Serial.print(strength[i]);
    Serial.print(' ');
  }
  Serial.print(F("error="));
  Serial.println(error);
}

void handleCommand(char *line) {
  switch (line[0]) {
    case 'G':
      stopBot();
      waitStarted = millis();
      lastSide = 1;
      mode = Waiting;
      Serial.println(F("Starting in 3 s."));
      break;
    case 'R':
      printReadings();
      break;
    case 'C':
      if (mode == Idle) calibrate();
      break;
    case 'W':
      if (mode == Idle) whiteLine = !whiteLine;
      break;
    case 'X':
      if (mode == Idle) steerSign = -steerSign;
      break;
    case '?':
      Serial.print(F("P/I/D: "));
      Serial.print(kp, 4);
      Serial.print(' ');
      Serial.print(ki, 4);
      Serial.print(' ');
      Serial.println(kd, 4);
      break;
    case 'T': {
      char *next = line + 1;
      float gains[3];
      for (uint8_t i = 0; i < 3; ++i) {
        char *end;
        gains[i] = strtod(next, &end);
        if (next == end || !isfinite(gains[i]) || gains[i] < 0 || gains[i] > 1) return;
        next = end;
      }
      kp = gains[0];
      ki = gains[1];
      kd = gains[2];
      resetController();
      break;
    }
  }
}

void handleSerial() {
  static char line[40];
  static uint8_t length = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '!' || c == 'S') {
      stopBot();
      length = 0;
      Serial.println(F("Stopped."));
    } else if (c == '\n' || c == '\r') {
      if (length && length < sizeof(line)) {
        line[length] = 0;
        handleCommand(line);
      }
      length = 0;
    } else if (length < sizeof(line)) {
      if (length < sizeof(line) - 1) line[length] = c;
      ++length;
    }
  }
}

bool isCrossing() {
  return strength[0] >= crossLevel && strength[2] >= crossLevel && strength[4] >= crossLevel;
}

void follow(int error) {
  if (!firstError) derivative += derivativeAlpha * ((error - previousError) / dt - derivative);
  firstError = false;
  previousError = error;
  float candidate = constrain(integral + ki * error * dt, -integralLimit, integralLimit);
  float pd = kp * error + kd * derivative;
  if (abs(pd + candidate) <= correctionLimit || (pd > correctionLimit && error < 0) ||
      (pd < -correctionLimit && error > 0)) integral = candidate;
  int trim = steerSign * int(constrain(pd + integral, -correctionLimit, correctionLimit));
  drive(baseSpeed + trim, baseSpeed - trim);
}

void startSearch(unsigned long now) {
  resetController();
  mode = Searching;
  searchStarted = now;
  innerPulse = 0;
}

void spiral(unsigned long now) {
  unsigned long elapsed = now - searchStarted;
  if (elapsed >= spiralMs + searchExtraMs) {
    stopBot();
    Serial.println(F("Line not found. Stopped."));
    return;
  }
  int outer = speedToPwm(spiralSpeed);
  float desired = outer * spiralEndRatio * min(elapsed, spiralMs) / spiralMs;
  int inner = int(desired);
  if (inner < pwmMin) {
    innerPulse += desired / pwmMin;
    inner = 0;
    if (innerPulse >= 1.0f) {
      inner = pwmMin;
      innerPulse -= 1.0f;
    }
  }
  motors(lastSide > 0 ? outer : inner, lastSide > 0 ? inner : outer);
}

void controlStep(unsigned long now) {
  if (mode == Idle) return;
  if (mode == Waiting) {
    if (now - waitStarted < startDelayMs) return;
    mode = Following;
  }

  int error = readError();
  bool across = isCrossing();
  if (mode == Searching) {
    if (abs(error) <= setpoint && !across) ++foundCount;
    else foundCount = 0;
    if (foundCount < reacquireConfirm) {
      spiral(now);
      return;
    }
    resetController();
    mode = Following;
  }

  if (across && !crossing) crossStarted = now;
  crossing = across;
  if (across && now - crossStarted < 120) {
    drive(baseSpeed, baseSpeed);
    return;
  }

  if (abs(error) > setpoint || across) {
    if (++lostCount >= lostConfirm) {
      startSearch(now);
      spiral(now);
    }
    return;
  }

  lostCount = 0;
  if (abs(error) > 80) lastSide = (error * steerSign > 0) ? 1 : -1;
  follow(error);
}

void setup() {
  pinMode(enA, OUTPUT); pinMode(inA1, OUTPUT); pinMode(inA2, OUTPUT);
  pinMode(enB, OUTPUT); pinMode(inB1, OUTPUT); pinMode(inB2, OUTPUT);
  pinMode(10, OUTPUT); pinMode(11, INPUT); pinMode(12, OUTPUT); pinMode(13, OUTPUT);
  digitalWrite(10, HIGH);
  stopBot();
  loadCalibration();
  Serial.begin(115200);
  Serial.println(F("LAB2 trial starts in 3 s. G restart, S stop, R read, C calibrate."));
  waitStarted = nextTick = millis();
  mode = Waiting;
}

void loop() {
  handleSerial();
  unsigned long now = millis();
  if ((long)(now - nextTick) >= 0) {
    nextTick += loopMs;
    if ((long)(now - nextTick) >= 0) nextTick = now + loopMs;
    controlStep(now);
  }
}

