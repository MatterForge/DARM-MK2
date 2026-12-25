// This is a test for DARM-MK2
// It is for controlling the angles of the robot CH1 for link 1 and CH2 for link 2
// Start position does not matter as there is no homing sequence. 

#include <AccelStepper.h>

// ---------------- MOTOR PINS ----------------

#define MOTOR1_DIR_PIN 2
#define MOTOR1_STEP_PIN 3
#define MOTOR2_DIR_PIN 4
#define MOTOR2_STEP_PIN 5

// ---------------- RECEIVER PINS ----------------

#define CH1_RECEIVER_PIN 18
#define CH2_RECEIVER_PIN 19

// ---------------- STEPPER SETTINGS ----------------

#define STEPS_PER_REVOLUTION 1600.0

// ---------------- STEPPERS ----------------

AccelStepper stepper1(AccelStepper::DRIVER, MOTOR1_STEP_PIN, MOTOR1_DIR_PIN);
AccelStepper stepper2(AccelStepper::DRIVER, MOTOR2_STEP_PIN, MOTOR2_DIR_PIN);

// ---------------- RECEIVER VARIABLES ----------------

volatile unsigned long ch1Start = 0, ch2Start = 0;
volatile unsigned long ch1Pulse = 1500, ch2Pulse = 1500;
volatile unsigned long ch1LastSignal = 0, ch2LastSignal = 0;

// ---------------- INTERRUPTS ----------------

void CH1_interrupt() {
  if (digitalRead(CH1_RECEIVER_PIN) == HIGH) ch1Start = micros();
  else {
    unsigned long pulse = micros() - ch1Start;
    if (pulse >= 900 && pulse <= 2100) {
      ch1Pulse = pulse;
      ch1LastSignal = millis();
    }
  }
}

void CH2_interrupt() {
  if (digitalRead(CH2_RECEIVER_PIN) == HIGH) ch2Start = micros();
  else {
    unsigned long pulse = micros() - ch2Start;
    if (pulse >= 900 && pulse <= 2100) {
      ch2Pulse = pulse;
      ch2LastSignal = millis();
    }
  }
}

// ---------------- SETUP ----------------

void setup() {
  Serial.begin(9600);

  pinMode(CH1_RECEIVER_PIN, INPUT);
  pinMode(CH2_RECEIVER_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(CH1_RECEIVER_PIN), CH1_interrupt, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CH2_RECEIVER_PIN), CH2_interrupt, CHANGE);

  stepper1.setMaxSpeed(1500);
  stepper2.setMaxSpeed(1500);
  stepper1.setSpeed(0);
  stepper2.setSpeed(0);
}

// ---------------- MOTOR CONTROL ----------------

void loop() {
  unsigned long ch1, ch2, ch1Time, ch2Time;

  noInterrupts();
  ch1 = ch1Pulse;
  ch2 = ch2Pulse;
  ch1Time = ch1LastSignal;
  ch2Time = ch2LastSignal;
  interrupts();

  float speed1 = 0, speed2 = 0;
  unsigned long currentTime = millis();

// MOTOR 1 - CONTROLLED BY CHANNEL 2
if (ch2Time != 0 && currentTime - ch2Time < 250)
  speed1 = (ch2 > 1470 && ch2 < 1530) ? 0 : map(ch2, 1000, 2000, -1500, 1500);

// MOTOR 2 - CONTROLLED BY CHANNEL 1
if (ch1Time != 0 && currentTime - ch1Time < 250)
  speed2 = (ch1 > 1470 && ch1 < 1530) ? 0 : map(ch1, 1000, 2000, -1500, 1500);

  speed1 = constrain(speed1, -1500, 1500);
  speed2 = constrain(speed2, -1500, 1500);

  stepper1.setSpeed(speed1);
  stepper2.setSpeed(speed2);

  // RUN BOTH MOTORS

  stepper1.runSpeed();
  stepper2.runSpeed();

  // ---------------- POSITION TRACKING ----------------

  long steps1 = stepper1.currentPosition();
  long steps2 = stepper2.currentPosition();

  float angle1 = (steps1 * 360.0) / STEPS_PER_REVOLUTION;
  float angle2 = (steps2 * 360.0) / STEPS_PER_REVOLUTION;

  // ---------------- SERIAL MONITOR ----------------

  static unsigned long lastPrint = 0;

  // if (millis() - lastPrint >= 200) {
  //   lastPrint = millis();

  //   Serial.print("Motor 1 | Steps: ");
  //   Serial.print(steps1);
  //   Serial.print(" | Angle: ");
  //   Serial.print(angle1, 2);
  //   Serial.print(" degrees");

  //   Serial.print(" || Motor 2 | Steps: ");
  //   Serial.print(steps2);
  //   Serial.print(" | Angle: ");
  //   Serial.print(angle2, 2);
  //   Serial.println(" degrees");
  // }
}
