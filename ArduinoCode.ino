#include <Stepper.h>

// ---------- Photoresistors ----------
// A0 = top-left      A1 = top-right
// A2 = bottom-left   A3 = bottom-right
const int ldrPins[4] = {A0, A1, A2, A3};

// ---------- 28BYJ-48 steppers (via ULN2003 driver boards) ----------
const int STEPS_PER_REV = 2048;   // full-step mode, after the gearbox

// Pan motor (left/right):  IN1=8, IN2=9, IN3=10, IN4=11
// Tilt motor (up/down):    IN1=4, IN2=5, IN3=6,  IN4=7
// NOTE: the Stepper library needs the pin order IN1, IN3, IN2, IN4
Stepper panMotor(STEPS_PER_REV, 8, 10, 9, 11);
Stepper tiltMotor(STEPS_PER_REV, 4, 6, 5, 7);

const int panPins[4]  = {8, 9, 10, 11};
const int tiltPins[4] = {4, 5, 6, 7};

// ---------- Tuning ----------
const int  NUM_SAMPLES  = 4;     // readings averaged per photoresistor
const int  SAMPLE_DELAY = 5;     // ms between samples
const int  DEADBAND     = 20;    // ignore differences smaller than this (0-1023)
const int  STEP_SIZE    = 8;     // steps per adjustment (~1.4 degrees)
const int  MOTOR_RPM    = 10;    // 28BYJ-48 is reliable up to about 10-15 RPM
const int  LOOP_DELAY   = 50;    // ms between adjustments

// If a motor turns AWAY from the light, flip its direction (1 or -1)
const int PAN_DIR  = 1;
const int TILT_DIR = 1;

// Travel limits in steps from the starting position (2048 steps = 360 degrees)
const int PAN_LIMIT  = 400;      // about +/-70 degrees
const int TILT_LIMIT = 400;

// Cut power to the coils when idle so the motors and driver boards stay cool.
// Set to false if you need the motors to hold position firmly.
const bool RELEASE_COILS = true;

int panPos  = 0;                 // current position in steps (0 = start)
int tiltPos = 0;

void setup() {
  Serial.begin(9600);
  panMotor.setSpeed(MOTOR_RPM);
  tiltMotor.setSpeed(MOTOR_RPM);
  releaseCoils();
}

// Reads one photoresistor NUM_SAMPLES times and returns the average
int readAveraged(int pin) {
  long sum = 0;
  for (int s = 0; s < NUM_SAMPLES; s++) {
    sum += analogRead(pin);
    delay(SAMPLE_DELAY);
  }
  return sum / NUM_SAMPLES;
}

void releaseCoils() {
  if (!RELEASE_COILS) return;
  for (int i = 0; i < 4; i++) {
    digitalWrite(panPins[i], LOW);
    digitalWrite(tiltPins[i], LOW);
  }
}

void loop() {
  // 1. Read all four sensors, each averaged over 4 samples
  //    (higher value = more light with the wiring used)
  int v[4];
  for (int i = 0; i < 4; i++) {
    v[i] = readAveraged(ldrPins[i]);
  }

  // 2. Average the sensors on each side
  int top    = (v[0] + v[1]) / 2;
  int bottom = (v[2] + v[3]) / 2;
  int left   = (v[0] + v[2]) / 2;
  int right  = (v[1] + v[3]) / 2;

  // 3. Calculate the imbalance in each direction
  int vertError  = top  - bottom;   // positive = top is brighter
  int horizError = left - right;    // positive = left is brighter

  // 4. Step the motors toward the brighter side until balanced
  if (abs(horizError) > DEADBAND) {
    int move = (horizError > 0 ? STEP_SIZE : -STEP_SIZE) * PAN_DIR;
    int newPos = constrain(panPos + move, -PAN_LIMIT, PAN_LIMIT);
    panMotor.step(newPos - panPos);
    panPos = newPos;
  }
  if (abs(vertError) > DEADBAND) {
    int move = (vertError > 0 ? STEP_SIZE : -STEP_SIZE) * TILT_DIR;
    int newPos = constrain(tiltPos + move, -TILT_LIMIT, TILT_LIMIT);
    tiltMotor.step(newPos - tiltPos);
    tiltPos = newPos;
  }

  releaseCoils();

  // 5. Print readings for tuning
  Serial.print("TL:"); Serial.print(v[0]);
  Serial.print(" TR:"); Serial.print(v[1]);
  Serial.print(" BL:"); Serial.print(v[2]);
  Serial.print(" BR:"); Serial.print(v[3]);
  Serial.print(" | vertErr:"); Serial.print(vertError);
  Serial.print(" horizErr:"); Serial.print(horizError);
  Serial.print(" | panPos:"); Serial.print(panPos);
  Serial.print(" tiltPos:"); Serial.println(tiltPos);

  delay(LOOP_DELAY);
}
