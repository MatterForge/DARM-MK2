//Starting position for link1 & 2 do not matter.
//Circular kinematic control scheme means that the robot will move in a circular path for ch1 and a linear path perpendicular to the base for CH2.
//The robot WILL move to targets outside of its physical workspace so be careful. The robot will print its current position to the serial monitor every 500ms.

#include <AccelStepper.h>
#include <math.h>

// ==========================================
// MOTOR PINS
// ==========================================

#define MOTOR1_DIR_PIN 2
#define MOTOR1_STEP_PIN 3

#define MOTOR2_DIR_PIN 4
#define MOTOR2_STEP_PIN 5

// MOTOR 1 = LEFT
// MOTOR 2 = RIGHT

// ==========================================
// RECEIVER PINS
// ==========================================

#define CH1_RECEIVER_PIN 18
#define CH2_RECEIVER_PIN 19

// ==========================================
// ROBOT DIMENSIONS
// CHANGE THESE TO YOUR ROBOT
// ==========================================

// Wheel radius in meters
const float WHEEL_RADIUS = 0.05;

// Distance between wheel centers in meters
const float TRACK_WIDTH = 0.30;

// ==========================================
// STEPPER CONFIGURATION
// ==========================================

const float MOTOR_STEPS = 200.0;
const float MICROSTEPS = 16.0;

// Gear ratio: motor revolutions / wheel revolutions
const float GEAR_RATIO = 1.0;

const float STEPS_PER_WHEEL_REV =
  MOTOR_STEPS * MICROSTEPS * GEAR_RATIO;

const float WHEEL_CIRCUMFERENCE =
  2.0 * PI * WHEEL_RADIUS;

const float STEPS_PER_METER =
  STEPS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE;

// ==========================================
// MOVEMENT LIMITS
// ==========================================

const float MAX_LINEAR_SPEED = 0.25;  // m/s
const float MAX_TURN_SPEED = 0.5;     // rad/s

const float MAX_STEP_SPEED = 1000;

// ==========================================
// RECEIVER VARIABLES
// ==========================================

volatile unsigned long ch1Start = 0;
volatile unsigned long ch2Start = 0;

volatile unsigned long ch1Pulse = 1500;
volatile unsigned long ch2Pulse = 1500;

volatile unsigned long ch1LastSignal = 0;
volatile unsigned long ch2LastSignal = 0;

// ==========================================
// STEPPERS
// ==========================================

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

// ==========================================
// ROBOT POSITION (ODOMETRY)
// ==========================================

// Position in meters
float robotX = 0;
float robotY = 0;

// Heading in radians
float robotTheta = 0;

// Previous motor positions
long previousLeftSteps = 0;
long previousRightSteps = 0;

// ==========================================
// RECEIVER INTERRUPTS
// ==========================================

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

void CH2_interrupt() {

  if (digitalRead(CH2_RECEIVER_PIN) == HIGH) {
    ch2Start = micros();
  }

  else {

    unsigned long pulse = micros() - ch2Start;

    if (pulse >= 900 && pulse <= 2100) {
      ch2Pulse = pulse;
      ch2LastSignal = millis();
    }
  }
}

// ==========================================
// JOYSTICK NORMALIZATION
// ==========================================

float readJoystick(unsigned long pulse) {

  float value = (pulse - 1500.0) / 500.0;

  value = constrain(value, -1.0, 1.0);

  // Deadband
  if (fabs(value) < 0.06) {
    return 0;
  }

  // Rescale after deadband
  if (value > 0) {
    value = (value - 0.06) / 0.94;
  }
  else {
    value = (value + 0.06) / 0.94;
  }

  return value;
}

// ==========================================
// FORWARD KINEMATICS / ODOMETRY
// ==========================================

void updateOdometry() {

  long leftSteps = stepper1.currentPosition();
  long rightSteps = stepper2.currentPosition();

  long deltaLeft = leftSteps - previousLeftSteps;
  long deltaRight = rightSteps - previousRightSteps;

  previousLeftSteps = leftSteps;
  previousRightSteps = rightSteps;

  // Convert steps into wheel distances
  float dLeft = deltaLeft / STEPS_PER_METER;
  float dRight = deltaRight / STEPS_PER_METER;

  // Differential drive forward kinematics
  float distance = (dRight + dLeft) / 2.0;

  float angleChange = (dRight - dLeft) / TRACK_WIDTH;

  // Update robot position
  float middleAngle = robotTheta + angleChange / 2.0;

  robotX += distance * cos(middleAngle);
  robotY += distance * sin(middleAngle);

  robotTheta += angleChange;

  // Keep angle between -PI and PI
  while (robotTheta > PI) robotTheta -= 2.0 * PI;
  while (robotTheta < -PI) robotTheta += 2.0 * PI;
}

// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(9600);

  pinMode(CH1_RECEIVER_PIN, INPUT);
  pinMode(CH2_RECEIVER_PIN, INPUT);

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

  stepper1.setMaxSpeed(MAX_STEP_SPEED);
  stepper2.setMaxSpeed(MAX_STEP_SPEED);

  stepper1.setSpeed(0);
  stepper2.setSpeed(0);

  previousLeftSteps = stepper1.currentPosition();
  previousRightSteps = stepper2.currentPosition();
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  unsigned long ch1, ch2;
  unsigned long ch1Time, ch2Time;

  noInterrupts();

  ch1 = ch1Pulse;
  ch2 = ch2Pulse;

  ch1Time = ch1LastSignal;
  ch2Time = ch2LastSignal;

  interrupts();

  unsigned long currentTime = millis();

  float linearVelocity = 0;
  float angularVelocity = 0;

  // ========================================
  // RC FAILSAFE
  // ========================================

  bool ch1Valid =
    ch1Time != 0 && currentTime - ch1Time < 250;

  bool ch2Valid =
    ch2Time != 0 && currentTime - ch2Time < 250;

  // ========================================
  // JOYSTICK -> CARTESIAN VELOCITY
  // ========================================

  if (ch1Valid) {
    linearVelocity =
      readJoystick(ch1) * MAX_LINEAR_SPEED;
  }

  if (ch2Valid) {
    angularVelocity =
      -readJoystick(ch2) * MAX_TURN_SPEED;
  }

  // ========================================
  // INVERSE KINEMATICS
  // ROBOT VELOCITY -> WHEEL VELOCITIES
  // ========================================

  float leftVelocity =
    linearVelocity - (angularVelocity * TRACK_WIDTH / 2.0);

  float rightVelocity =
    linearVelocity + (angularVelocity * TRACK_WIDTH / 2.0);

  // ========================================
  // WHEEL VELOCITY -> STEPPER SPEED
  // ========================================

  float leftStepsPerSecond =
    leftVelocity * STEPS_PER_METER;

  float rightStepsPerSecond =
    rightVelocity * STEPS_PER_METER;

  // Limit motor speeds
  leftStepsPerSecond =
    constrain(leftStepsPerSecond,
              -MAX_STEP_SPEED,
              MAX_STEP_SPEED);

  rightStepsPerSecond =
    constrain(rightStepsPerSecond,
              -MAX_STEP_SPEED,
              MAX_STEP_SPEED);

  // ========================================
  // COMMAND BOTH MOTORS
  // ========================================

  stepper1.setSpeed(leftStepsPerSecond);
  stepper2.setSpeed(rightStepsPerSecond);

  stepper1.runSpeed();
  stepper2.runSpeed();

  // ========================================
  // UPDATE FORWARD KINEMATICS
  // ========================================

  updateOdometry();

}
