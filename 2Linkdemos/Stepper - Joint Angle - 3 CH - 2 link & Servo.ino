
#include <AccelStepper.h>
#include <Servo.h>

// =====================================================
// DARM-MK2
// NON-BLOCKING STEPPER + SERVO CONTROL
// =====================================================

// ---------------- MOTOR PINS ----------------

#define MOTOR1_DIR_PIN 2
#define MOTOR1_STEP_PIN 3

#define MOTOR2_DIR_PIN 4
#define MOTOR2_STEP_PIN 5

// ---------------- RECEIVER PINS ----------------

#define CH1_RECEIVER_PIN 18
#define CH2_RECEIVER_PIN 19
#define CH3_RECEIVER_PIN 20

// ---------------- SERVO ----------------

#define SERVO_PIN 23

// ---------------- STEPPER SETTINGS ----------------

#define STEPS_PER_REVOLUTION 1600.0

// ---------------- STEPPERS ----------------

AccelStepper stepper1(
  AccelStepper::DRIVER,
  MOTOR1_STEP_PIN,
  MOTOR1_DIR_PIN
);

AccelStepper stepper2(
  AccelStepper::DRIVER,
  MOTOR2_STEP_PIN,
  MOTOR2_DIR_PIN
);

// ---------------- SERVO ----------------

Servo myServo;

// =====================================================
// RECEIVER VARIABLES
// =====================================================

volatile unsigned long ch1Start = 0;
volatile unsigned long ch2Start = 0;
volatile unsigned long ch3Start = 0;

volatile unsigned long ch1Pulse = 1500;
volatile unsigned long ch2Pulse = 1500;
volatile unsigned long ch3Pulse = 1500;

volatile unsigned long ch1LastSignal = 0;
volatile unsigned long ch2LastSignal = 0;
volatile unsigned long ch3LastSignal = 0;

// =====================================================
// LINK 2 STABILITY SETTINGS
// =====================================================

// CH1 controls Link 2

const int LINK2_NEUTRAL_MIN = 1450;
const int LINK2_NEUTRAL_MAX = 1550;

const int LINK2_MIN_PULSE = 1000;
const int LINK2_MAX_PULSE = 2000;

// Require consecutive readings outside neutral

const int LINK2_CONFIRM_READINGS = 3;

int link2ConfirmCount = 0;

bool link2Active = false;

// =====================================================
// SERVO SETTINGS
// =====================================================

const int minAngle = 100;
const int maxAngle = 135;

const int deadband = 3;

const float smoothing = 0.1;

float currentAngle = 90;
float targetAngle = 90;

// =====================================================
// TIMING
// =====================================================

unsigned long lastServoUpdate = 0;
unsigned long lastPrint = 0;

const unsigned long servoInterval = 10;
const unsigned long printInterval = 500;

// =====================================================
// RECEIVER INTERRUPTS
// =====================================================

// ---------------- CHANNEL 1 ----------------

void CH1_interrupt() {

  if (digitalRead(CH1_RECEIVER_PIN) == HIGH) {

    ch1Start = micros();

  } else {

    unsigned long pulse = micros() - ch1Start;

    if (pulse >= LINK2_MIN_PULSE &&
        pulse <= LINK2_MAX_PULSE) {

      ch1Pulse = pulse;
      ch1LastSignal = millis();

    }
  }
}

// ---------------- CHANNEL 2 ----------------

void CH2_interrupt() {

  if (digitalRead(CH2_RECEIVER_PIN) == HIGH) {

    ch2Start = micros();

  } else {

    unsigned long pulse = micros() - ch2Start;

    if (pulse >= 900 && pulse <= 2100) {

      ch2Pulse = pulse;
      ch2LastSignal = millis();

    }
  }
}

// ---------------- CHANNEL 3 ----------------

void CH3_interrupt() {

  if (digitalRead(CH3_RECEIVER_PIN) == HIGH) {

    ch3Start = micros();

  } else {

    unsigned long pulse = micros() - ch3Start;

    if (pulse >= 900 && pulse <= 2100) {

      ch3Pulse = pulse;
      ch3LastSignal = millis();

    }
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(9600);

  // Receiver inputs

  pinMode(CH1_RECEIVER_PIN, INPUT);
  pinMode(CH2_RECEIVER_PIN, INPUT);
  pinMode(CH3_RECEIVER_PIN, INPUT);

  // Attach interrupts

  attachInterrupt(
    digitalPinToInterrupt(CH1_RECEIVER_PIN),
    CH1_interrupt,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(CH2_RECEIVER_PIN),
    CH2_interrupt,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(CH3_RECEIVER_PIN),
    CH3_interrupt,
    CHANGE
  );

  // Stepper settings

  stepper1.setMaxSpeed(1500);
  stepper2.setMaxSpeed(1500);

  stepper1.setSpeed(0);
  stepper2.setSpeed(0);

  // Servo setup

  myServo.attach(SERVO_PIN);

  myServo.write(90);

}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  unsigned long ch1, ch2, ch3;
  unsigned long ch1Time, ch2Time, ch3Time;

  unsigned long currentTime = millis();

  // -------------------------------------------------
  // READ RECEIVER VALUES SAFELY
  // -------------------------------------------------

  noInterrupts();

  ch1 = ch1Pulse;
  ch2 = ch2Pulse;
  ch3 = ch3Pulse;

  ch1Time = ch1LastSignal;
  ch2Time = ch2LastSignal;
  ch3Time = ch3LastSignal;

  interrupts();

  // =================================================
  // STEPPER MOTOR 1 - LINK 1 - CH2
  // =================================================

  float speed1 = 0;

  if (ch2Time != 0 && currentTime - ch2Time < 250) {

    speed1 = (ch2 > 1470 && ch2 < 1530)
      ? 0
      : map(ch2, 1000, 2000, -1500, 1500);

  }

  speed1 = constrain(speed1, -1500, 1500);

  stepper1.setSpeed(speed1);

  // =================================================
  // STEPPER MOTOR 2 - LINK 2 - CH1
  // =================================================

  float speed2 = 0;

  // Check receiver signal

  if (ch1Time != 0 && currentTime - ch1Time < 250) {

    // Check whether stick is in neutral position

    if (ch1 >= LINK2_NEUTRAL_MIN &&
        ch1 <= LINK2_NEUTRAL_MAX) {

      // Immediately stop Link 2

      speed2 = 0;

      link2ConfirmCount = 0;
      link2Active = false;

    }

    else {

      // Require consecutive readings before movement

      if (link2ConfirmCount < LINK2_CONFIRM_READINGS) {

        link2ConfirmCount++;

      }

      if (link2ConfirmCount >= LINK2_CONFIRM_READINGS) {

        link2Active = true;

      }

      // Only allow movement after confirmation

      if (link2Active) {

        speed2 = map(
          ch1,
          1000,
          2000,
          -1500,
          1500
        );

      }

    }

  }

  else {

    // Receiver signal lost

    speed2 = 0;

    link2ConfirmCount = 0;
    link2Active = false;

  }

  speed2 = constrain(speed2, -1500, 1500);

  stepper2.setSpeed(speed2);

  // =================================================
  // RUN BOTH STEPPERS
  // =================================================

  stepper1.runSpeed();
  stepper2.runSpeed();

  // =================================================
  // SERVO CONTROL - CH3
  // =================================================

  if (ch3Time != 0 && currentTime - ch3Time < 250) {

    int newAngle = map(
      ch3,
      1000,
      2000,
      minAngle,
      maxAngle
    );

    newAngle = constrain(
      newAngle,
      minAngle,
      maxAngle
    );

    if (abs(newAngle - targetAngle) > deadband) {

      targetAngle = newAngle;

    }

  }

  // =================================================
  // SERVO SMOOTHING
  // =================================================

  if (currentTime - lastServoUpdate >= servoInterval) {

    lastServoUpdate = currentTime;

    currentAngle +=
      (targetAngle - currentAngle) * smoothing;

    myServo.write((int)currentAngle);

  }

  // =================================================
  // POSITION TRACKING
  // =================================================

  long steps1 = stepper1.currentPosition();
  long steps2 = stepper2.currentPosition();

  float angle1 =
    (steps1 * 360.0) / STEPS_PER_REVOLUTION;

  float angle2 =
    (steps2 * 360.0) / STEPS_PER_REVOLUTION;

  // =================================================
  // SERIAL MONITOR
  // =================================================

  if (currentTime - lastPrint >= printInterval) {

    lastPrint = currentTime;

    Serial.print("Link 1: ");
    Serial.print(angle1, 2);

    Serial.print(" | Link 2: ");
    Serial.print(angle2, 2);

    Serial.print(" | CH1: ");
    Serial.print(ch1);

    Serial.print(" | Link 2 Active: ");
    Serial.print(link2Active);

    Serial.print(" | Servo: ");
    Serial.println(currentAngle);

  }

}
