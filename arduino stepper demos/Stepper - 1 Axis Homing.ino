
#include <AccelStepper.h>

// ---------------- MOTOR PINS ----------------

#define MOTOR1_DIR_PIN 2
#define MOTOR1_STEP_PIN 3

// ---------------- RECEIVER PIN ----------------

#define CH1_RECEIVER_PIN 18

// ---------------- HOME SWITCH ----------------

#define HOME_SWITCH_PIN 6

// ---------------- MOTOR SETTINGS ----------------

#define MOTOR_STEPS 200
#define MICROSTEPS 16
#define GEAR_RATIO 1.0

#define MAX_SPEED 4000
#define HOME_SPEED 300

#define MAX_ANGLE 180.0

const float STEPS_PER_REV = MOTOR_STEPS * MICROSTEPS * GEAR_RATIO;
const float STEPS_PER_DEGREE = STEPS_PER_REV / 360.0;

// ---------------- STEPPER ----------------

AccelStepper stepper1(AccelStepper::DRIVER, MOTOR1_STEP_PIN, MOTOR1_DIR_PIN);

// ---------------- RECEIVER VARIABLES ----------------

volatile unsigned long ch1Start = 0;
volatile unsigned long ch1Pulse = 1500;
volatile unsigned long ch1LastSignal = 0;

// ---------------- POSITION VARIABLES ----------------

long maxPosition = 0;
unsigned long lastPrint = 0;

// ---------------- RECEIVER INTERRUPT ----------------

void CH1_interrupt() {
  if (digitalRead(CH1_RECEIVER_PIN) == HIGH) {
    ch1Start = micros();
  }
  else {
    unsigned long pulse = micros() - ch1Start;

    if (pulse >= 900 && pulse <= 2100) {
      ch1Pulse = pulse;
      ch1LastSignal = millis();
    }
  }
}

// ---------------- HOMING ----------------

void homeMotor() {

  Serial.println("Homing motor...");

  stepper1.setSpeed(-HOME_SPEED);

  unsigned long startTime = millis();

  while (digitalRead(HOME_SWITCH_PIN) == HIGH) {

    stepper1.runSpeed();

    if (millis() - startTime > 30000) {
      stepper1.setSpeed(0);
      Serial.println("HOMING FAILED - CHECK SWITCH");
      while (true);
    }
  }

  stepper1.setSpeed(0);

  delay(20);

  if (digitalRead(HOME_SWITCH_PIN) == HIGH) {
    Serial.println("HOMING FAILED - SWITCH ERROR");
    while (true);
  }

  stepper1.setCurrentPosition(0);

  Serial.println("HOME POSITION ESTABLISHED");
  Serial.println("Position: 0 steps | Angle: 0 degrees");
}

// ---------------- SETUP ----------------

void setup() {

  Serial.begin(9600);

  pinMode(CH1_RECEIVER_PIN, INPUT);
  pinMode(HOME_SWITCH_PIN, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(CH1_RECEIVER_PIN),
    CH1_interrupt,
    CHANGE
  );

  stepper1.setMaxSpeed(MAX_SPEED);
  stepper1.setSpeed(0);

  maxPosition = MAX_ANGLE * STEPS_PER_DEGREE;

  homeMotor();
}

// ---------------- MOTOR CONTROL ----------------

void loop() {

  unsigned long ch1;
  unsigned long ch1Time;

  noInterrupts();
  ch1 = ch1Pulse;
  ch1Time = ch1LastSignal;
  interrupts();

  float motorSpeed = 0;

  unsigned long currentTime = millis();

  // ---------------- RC CONTROL ----------------

  if (ch1Time != 0 && currentTime - ch1Time < 250) {

    if (ch1 > 1470 && ch1 < 1530) {
      motorSpeed = 0;
    }
    else {
      motorSpeed = map(ch1, 1000, 2000, -MAX_SPEED, MAX_SPEED);
    }
  }

  // ---------------- POSITION LIMITS ----------------

  long currentPosition = stepper1.currentPosition();

  if (currentPosition <= 0 && motorSpeed < 0)
    motorSpeed = 0;

  if (currentPosition >= maxPosition && motorSpeed > 0)
    motorSpeed = 0;

  // ---------------- RUN MOTOR ----------------

  stepper1.setSpeed(motorSpeed);
  stepper1.runSpeed();

  // ---------------- CALCULATE ANGLE ----------------

  currentPosition = stepper1.currentPosition();

  float currentAngle = currentPosition / STEPS_PER_DEGREE;

  // ---------------- PRINT POSITION ----------------

  if (currentTime - lastPrint >= 100) {

    lastPrint = currentTime;

    Serial.print("Steps: ");
    Serial.print(currentPosition);

    Serial.print(" | Angle: ");
    Serial.print(currentAngle, 2);

    Serial.println(" degrees");
  }
}
