// gimbal_firmware_v2: sketch_nov17a + run-time pitch speed command ("Snnn\n"). Key protocol unchanged.
#include <Servo.h>

Servo yawServo;
Servo pitchServo;

// Arduino signal pins
const int YAW_PIN = 9;
const int PITCH_PIN = 10;

// Yaw: 270-degree positional servo
const float YAW_MIN = 0.0;
const float YAW_MAX = 270.0;
const float YAW_SPEED = 45.0;  // degrees/second

// Verify these endpoints for your exact DSS model
const int YAW_MIN_US = 500;
const int YAW_MAX_US = 2500;

// Pitch: INJORA INJS035-360 continuous-rotation servo
// Spec: 500-2500 us, 1500 us neutral (stop), 4 us deadband, 4.8-6.0 V.
// Unlike the 270 (pulse = angle), pulse here = speed:
//   500 us = full speed one way, 1500 us = stop, 2500 us = full speed other way
const int PITCH_MIN_US  = 500;
const int PITCH_MAX_US  = 2500;
const int PITCH_STOP_US = 1500;

// Trim if the servo creeps when it should be stopped (e.g. -10 or +10)
const int PITCH_TRIM_US = 0;

// Fraction of full speed (0.0-1.0) used when a key is held.
// Adjust experimentally for 45 degrees/second.
// v2: settable at run time with "Snnn\n" (nnn = percent of full speed, 000-100), e.g. "S050\n".
// The board replies "SPEED 0.50". Default 0.75 = the speed all 12/05 calibrations used.
float PITCH_SPEED = 0.75;

// Map a speed from -1.0 (full CCW) to +1.0 (full CW) onto the servo's pulse curve
int pitchPulse(float speed) {
  speed = constrain(speed, -1.0, 1.0);
  int halfSpan = (speed >= 0) ? (PITCH_MAX_US - PITCH_STOP_US)
                              : (PITCH_STOP_US - PITCH_MIN_US);
  return constrain(round(PITCH_STOP_US + PITCH_TRIM_US + speed * halfSpan),
                   PITCH_MIN_US, PITCH_MAX_US);
}

// Reverse signs if installation reverses either axis
const int YAW_DIRECTION = 1;
const int PITCH_DIRECTION = 1;

// Starting yaw position
float yawAngle = 135.0;

// Keyboard states
bool leftHeld = false;
bool rightHeld = false;
bool upHeld = false;
bool downHeld = false;

unsigned long lastUpdate = 0;
unsigned long lastCommand = 0;

const unsigned long UPDATE_MS = 20;
const unsigned long TIMEOUT_MS = 250;

// Serial message buffer
char command[5];
int commandIndex = 0;
bool speedMode = false;      // v2: reading an "Snnn" speed command
int speedDigits = 0;
int speedValue = 0;

void stopMotion() {
  leftHeld = false;
  rightHeld = false;
  upHeld = false;
  downHeld = false;
  pitchServo.writeMicroseconds(pitchPulse(0));
}

void readCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == 'S') {                       // v2: start of a speed command
      speedMode = true; speedDigits = 0; speedValue = 0; commandIndex = 0;
      continue;
    }
    if (speedMode) {
      if (c >= '0' && c <= '9' && speedDigits < 3) {
        speedValue = speedValue * 10 + (c - '0'); speedDigits++;
      } else if (c == '\n') {
        if (speedDigits == 3 && speedValue <= 100) {
          PITCH_SPEED = speedValue / 100.0;
          Serial.print("SPEED "); Serial.println(PITCH_SPEED, 2);
        }
        speedMode = false;
      } else {
        speedMode = false;
      }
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
    }
    else if (c == '0' || c == '1') {
      if (commandIndex < 4) {
        command[commandIndex++] = c;
      } else {
        commandIndex = 0;
      }
    }
    else {
      commandIndex = 0;
    }
  }
}

void setup() {
  Serial.begin(115200);

  // Servo.h clamps writeMicroseconds() to 544-2400 us unless the range is given here
  yawServo.attach(YAW_PIN, YAW_MIN_US, YAW_MAX_US);
  pitchServo.attach(PITCH_PIN, PITCH_MIN_US, PITCH_MAX_US);

  // Initialize servos
  yawServo.writeMicroseconds(1500);
  pitchServo.writeMicroseconds(pitchPulse(0));

  lastUpdate = millis();
  lastCommand = millis();
}

void loop() {
  readCommands();

  unsigned long now = millis();

  // Safety stop if computer stops communicating
  if (now - lastCommand > TIMEOUT_MS) {
    stopMotion();
  }

  if (now - lastUpdate >= UPDATE_MS) {
    float dt = (now - lastUpdate) / 1000.0;
    lastUpdate = now;

    // Yaw: left = clockwise, right = CCW
    int yawInput = 0;

    if (leftHeld && !rightHeld) {
      yawInput = 1;
    }
    else if (rightHeld && !leftHeld) {
      yawInput = -1;
    }

    // Integrate commanded angular velocity
    yawAngle += yawInput * YAW_DIRECTION
                * YAW_SPEED * dt;

    yawAngle = constrain(yawAngle,
                         YAW_MIN, YAW_MAX);

    int yawPulse = round(
      YAW_MIN_US +
      (yawAngle / 270.0) *
      (YAW_MAX_US - YAW_MIN_US)
    );

    yawServo.writeMicroseconds(yawPulse);

    // Pitch: up = clockwise, down = CCW
    int pitchInput = 0;

    if (upHeld && !downHeld) {
      pitchInput = 1;
    }
    else if (downHeld && !upHeld) {
      pitchInput = -1;
    }

    pitchInput *= PITCH_DIRECTION;

    pitchServo.writeMicroseconds(pitchPulse(pitchInput * PITCH_SPEED));
  }
}