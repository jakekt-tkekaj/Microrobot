// gimbal_firmware_v3: v2 + smooth, adaptive speed control (6 Dec 2026).
// Key protocol unchanged: "LRUD\n" (e.g. "0010\n" = UP), stops after 250 ms without a command.
// Speed commands (each answered with one line, so the host can confirm):
//   "Snnn\n"  pitch speed, percent of full (000-100)            -> "SPEED 0.50"      (as v2)
//   "Pnnnn\n" pitch speed, per mille of full (0000-1000), finer   -> "SPEED 0.375"
//   "Ynnn\n"  yaw rate while LEFT/RIGHT is held, deg/s (001-180)  -> "YAWRATE 20.0"
//   "Annn\n"  pitch ramp, full-scale per second x10 (001-999)     -> "ACCEL 2.0"
// Pitch no longer jumps: the commanded spin ramps toward its target at ACCEL (full scale per s),
// so starts, stops, speed changes and reversals are smooth. Yaw also eases in over YAW_EASE_S.
#include <Servo.h>

Servo yawServo;
Servo pitchServo;

const int YAW_PIN = 9;
const int PITCH_PIN = 10;

const float YAW_MIN = 0.0;
const float YAW_MAX = 270.0;
float YAW_RATE = 45.0;            // deg/s while a yaw key is held (v3: settable, "Ynnn")
const float YAW_EASE_S = 0.08;    // yaw rate ramps in/out over this time

const int YAW_MIN_US = 500;
const int YAW_MAX_US = 2500;

const int PITCH_MIN_US  = 500;
const int PITCH_MAX_US  = 2500;
const int PITCH_STOP_US = 1500;
const int PITCH_TRIM_US = 0;

float PITCH_SPEED = 0.75;         // magnitude used while UP/DOWN is held ("Snnn"/"Pnnnn")
float PITCH_ACCEL = 2.0;          // full scale per second ("Annn" = x10)
float pitchNow = 0.0;             // ramped signed spin command, -1..1
float yawRateNow = 0.0;           // eased signed yaw rate, deg/s

int pitchPulse(float speed) {
  speed = constrain(speed, -1.0, 1.0);
  int halfSpan = (speed >= 0) ? (PITCH_MAX_US - PITCH_STOP_US) : (PITCH_STOP_US - PITCH_MIN_US);
  return constrain(round(PITCH_STOP_US + PITCH_TRIM_US + speed * halfSpan), PITCH_MIN_US, PITCH_MAX_US);
}

const int YAW_DIRECTION = 1;
const int PITCH_DIRECTION = 1;

float yawAngle = 135.0;

bool leftHeld = false, rightHeld = false, upHeld = false, downHeld = false;

unsigned long lastUpdate = 0;
unsigned long lastCommand = 0;
const unsigned long UPDATE_MS = 10;     // v3: 100 Hz servo update (was 50 Hz)
const unsigned long TIMEOUT_MS = 250;

char command[5];
int commandIndex = 0;
char numMode = 0;          // 'S', 'P', 'Y', 'A' while reading a numeric command
int numDigits = 0;
long numValue = 0;

void stopMotion() {
  leftHeld = rightHeld = upHeld = downHeld = false;   // the ramp brings the spin down smoothly
}

void finishNumber() {
  if (numMode == 'S' && numDigits == 3 && numValue <= 100) {
    PITCH_SPEED = numValue / 100.0;
    Serial.print("SPEED "); Serial.println(PITCH_SPEED, 2);
  } else if (numMode == 'P' && numDigits == 4 && numValue <= 1000) {
    PITCH_SPEED = numValue / 1000.0;
    Serial.print("SPEED "); Serial.println(PITCH_SPEED, 3);
  } else if (numMode == 'Y' && numDigits == 3 && numValue >= 1 && numValue <= 180) {
    YAW_RATE = numValue;
    Serial.print("YAWRATE "); Serial.println(YAW_RATE, 1);
  } else if (numMode == 'A' && numDigits == 3 && numValue >= 1) {
    PITCH_ACCEL = numValue / 10.0;
    Serial.print("ACCEL "); Serial.println(PITCH_ACCEL, 1);
  }
  numMode = 0;
}

void readCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'S' || c == 'P' || c == 'Y' || c == 'A') {
      numMode = c; numDigits = 0; numValue = 0; commandIndex = 0;
      continue;
    }
    if (numMode) {
      if (c >= '0' && c <= '9' && numDigits < 4) { numValue = numValue * 10 + (c - '0'); numDigits++; }
      else if (c == '\n') finishNumber();
      else numMode = 0;
      continue;
    }
    if (c == '\n') {
      if (commandIndex == 4) {
        leftHeld  = (command[0] == '1');
        rightHeld = (command[1] == '1');
        upHeld    = (command[2] == '1');
        downHeld  = (command[3] == '1');
        lastCommand = millis();
      }
      commandIndex = 0;
    } else if (c == '0' || c == '1') {
      if (commandIndex < 4) command[commandIndex++] = c; else commandIndex = 0;
    } else {
      commandIndex = 0;
    }
  }
}

void setup() {
  Serial.begin(115200);
  yawServo.attach(YAW_PIN, YAW_MIN_US, YAW_MAX_US);
  pitchServo.attach(PITCH_PIN, PITCH_MIN_US, PITCH_MAX_US);
  yawServo.writeMicroseconds(1500);
  pitchServo.writeMicroseconds(pitchPulse(0));
  lastUpdate = millis();
  lastCommand = millis();
}

void loop() {
  readCommands();
  unsigned long now = millis();
  if (now - lastCommand > TIMEOUT_MS) stopMotion();

  if (now - lastUpdate >= UPDATE_MS) {
    float dt = (now - lastUpdate) / 1000.0;
    lastUpdate = now;

    // Yaw: left = clockwise, right = CCW; the rate eases in/out
    int yawInput = 0;
    if (leftHeld && !rightHeld) yawInput = 1;
    else if (rightHeld && !leftHeld) yawInput = -1;
    float yawTarget = yawInput * YAW_RATE;
    float k = constrain(dt / YAW_EASE_S, 0.0, 1.0);
    yawRateNow += (yawTarget - yawRateNow) * k;
    yawAngle += YAW_DIRECTION * yawRateNow * dt;
    yawAngle = constrain(yawAngle, YAW_MIN, YAW_MAX);
    yawServo.writeMicroseconds(round(YAW_MIN_US + (yawAngle / 270.0) * (YAW_MAX_US - YAW_MIN_US)));

    // Pitch: up = clockwise, down = CCW; ramped toward the target at PITCH_ACCEL
    int pitchInput = 0;
    if (upHeld && !downHeld) pitchInput = 1;
    else if (downHeld && !upHeld) pitchInput = -1;
    float target = pitchInput * PITCH_DIRECTION * PITCH_SPEED;
    float step = PITCH_ACCEL * dt;
    if (pitchNow < target) pitchNow = min(pitchNow + step, target);
    else if (pitchNow > target) pitchNow = max(pitchNow - step, target);
    pitchServo.writeMicroseconds(pitchPulse(pitchNow));
  }
}
