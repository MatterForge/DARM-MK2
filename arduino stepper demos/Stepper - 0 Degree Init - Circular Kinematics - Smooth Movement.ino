
#include <AccelStepper.h>
#include <math.h>

// =================================================
// MOTOR PINS
// =================================================

#define MOTOR1_DIR_PIN 2
#define MOTOR1_STEP_PIN 3

#define MOTOR2_DIR_PIN 4
#define MOTOR2_STEP_PIN 5

// =================================================
// RECEIVER PINS
// =================================================

#define CH1_RECEIVER_PIN 18
#define CH2_RECEIVER_PIN 19

// =================================================
// ROBOT DIMENSIONS (METERS)
// =================================================

const float L1 = 0.100;
const float L2 = 0.100;

// =================================================
// STEPPER CONFIGURATION
// =================================================

const float STEPS_PER_REV = 3200.0;

// Transmission ratios:
// Set to 1.0 for direct 1:1 drive.

const float GEAR_RATIO_1 = 1.0;
const float GEAR_RATIO_2 = 1.0;

// Motor direction correction.
// Change to -1 if a motor rotates backwards.

const float MOTOR1_DIRECTION = 1.0;
const float MOTOR2_DIRECTION = 1.0;

const float STEPS_1 = STEPS_PER_REV * GEAR_RATIO_1;
const float STEPS_2 = STEPS_PER_REV * GEAR_RATIO_2;

// =================================================
// INITIAL LINK ANGLES
// IMPORTANT: SET THESE TO YOUR PHYSICAL ROBOT!
// =================================================

// Angles are measured counterclockwise from +X.
// These are example starting angles, not homing.

const float INITIAL_THETA1_DEG = 45.0;
const float INITIAL_THETA2_DEG = 135.0;

const float DEG_TO_RAD = PI / 180.0;

// =================================================
// MOVEMENT LIMITS
// =================================================

const float MAX_X_SPEED = 0.040;  // meters/second
const float MAX_Y_SPEED = 0.040;  // meters/second

const float MAX_MOTOR_SPEED = 1500.0; // steps/second

const float JOYSTICK_DEADBAND = 0.06;

// Singularity protection
const float MIN_SINGULARITY = 0.10;

// =================================================
// STEPPERS
// =================================================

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

// =================================================
// RECEIVER VARIABLES
// =================================================

volatile unsigned long ch1Start = 0;
volatile unsigned long ch2Start = 0;

volatile unsigned long ch1Pulse = 1500;
volatile unsigned long ch2Pulse = 1500;

volatile unsigned long ch1LastSignal = 0;
volatile unsigned long ch2LastSignal = 0;

// =================================================
// ROBOT STATE
// =================================================

float theta1 = INITIAL_THETA1_DEG * DEG_TO_RAD;
float theta2 = INITIAL_THETA2_DEG * DEG_TO_RAD;

float robotX = 0;
float robotY = 0;

// =================================================
// TIMING
// =================================================

unsigned long previousLoopTime = 0;

// =================================================
// RECEIVER INTERRUPTS
// =================================================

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

// =================================================
// JOYSTICK NORMALIZATION
// =================================================

float joystickValue(unsigned long pulse) {

  float value = (pulse - 1500.0) / 500.0;

  value = constrain(value, -1.0, 1.0);

  if (fabs(value) < JOYSTICK_DEADBAND) {
    return 0;
  }

  if (value > 0) {
    value = (value - JOYSTICK_DEADBAND) /
            (1.0 - JOYSTICK_DEADBAND);
  }
  else {
    value = (value + JOYSTICK_DEADBAND) /
            (1.0 - JOYSTICK_DEADBAND);
  }

  return value;
}

// =================================================
// FORWARD KINEMATICS
// =================================================

void calculateFK() {

  robotX =
    L1 * cos(theta1) +
    L2 * cos(theta2);

  robotY =
    L1 * sin(theta1) +
    L2 * sin(theta2);
}

// =================================================
// UPDATE JOINT ANGLES FROM MOTOR POSITIONS
// =================================================

void updateJointAngles() {

  theta1 =
    INITIAL_THETA1_DEG * DEG_TO_RAD +
    MOTOR1_DIRECTION *
    stepper1.currentPosition() *
    (2.0 * PI / STEPS_1);

  theta2 =
    INITIAL_THETA2_DEG * DEG_TO_RAD +
    MOTOR2_DIRECTION *
    stepper2.currentPosition() *
    (2.0 * PI / STEPS_2);
}

// =================================================
// INVERSE JACOBIAN
// CARTESIAN VELOCITY -> JOINT VELOCITY
// =================================================

bool calculateIKVelocity(
  float vx,
  float vy,
  float &omega1,
  float &omega2
) {

  float s1 = sin(theta1);
  float c1 = cos(theta1);

  float s2 = sin(theta2);
  float c2 = cos(theta2);

  float determinant =
    L1 * L2 * sin(theta2 - theta1);

  // Avoid singular configurations
  if (fabs(determinant) < MIN_SINGULARITY * L1 * L2) {

    omega1 = 0;
    omega2 = 0;

    return false;
  }

  // Inverse Jacobian

  omega1 =
    (c2 * vx + s2 * vy) /
    (L1 * sin(theta2 - theta1));

  omega2 =
    -(c1 * vx + s1 * vy) /
    (L2 * sin(theta2 - theta1));

  return true;
}

// =================================================
// SETUP
// =================================================

void setup() {

  Serial.begin(115200);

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

  stepper1.setMaxSpeed(MAX_MOTOR_SPEED);
  stepper2.setMaxSpeed(MAX_MOTOR_SPEED);

  stepper1.setSpeed(0);
  stepper2.setSpeed(0);

  stepper1.setCurrentPosition(0);
  stepper2.setCurrentPosition(0);

  calculateFK();

  previousLoopTime = micros();

}

// =================================================
// MAIN LOOP
// =================================================

void loop() {

  // -----------------------------------------------
  // READ RECEIVER
  // -----------------------------------------------

  unsigned long ch1, ch2;
  unsigned long ch1Time, ch2Time;

  noInterrupts();

  ch1 = ch1Pulse;
  ch2 = ch2Pulse;

  ch1Time = ch1LastSignal;
  ch2Time = ch2LastSignal;

  interrupts();

  unsigned long now = millis();

  bool signalValid =
    ch1Time != 0 &&
    ch2Time != 0 &&
    now - ch1Time < 250 &&
    now - ch2Time < 250;

  // -----------------------------------------------
  // TIMING
  // -----------------------------------------------

  unsigned long currentMicros = micros();

  float dt =
    (currentMicros - previousLoopTime) / 1000000.0;

  previousLoopTime = currentMicros;

  // Ignore unusually large timing gaps
  if (dt <= 0 || dt > 0.05) {
    dt = 0;
  }

  // -----------------------------------------------
  // UPDATE CURRENT JOINT ANGLES
  // -----------------------------------------------

  updateJointAngles();

  calculateFK();

  // -----------------------------------------------
  // CARTESIAN JOYSTICK COMMANDS
  // -----------------------------------------------

  float vx = 0;
  float vy = 0;

  if (signalValid) {

    vx = joystickValue(ch1) * MAX_X_SPEED;

    vy = joystickValue(ch2) * MAX_Y_SPEED;
  }

  // -----------------------------------------------
  // INVERSE JACOBIAN
  // -----------------------------------------------

  float omega1 = 0;
  float omega2 = 0;

  bool reachable =
    calculateIKVelocity(vx, vy, omega1, omega2);

  // -----------------------------------------------
  // JOINT VELOCITY -> STEPPER VELOCITY
  // -----------------------------------------------

  float motorSpeed1 =
    omega1 * STEPS_1 / (2.0 * PI) *
    MOTOR1_DIRECTION;

  float motorSpeed2 =
    omega2 * STEPS_2 / (2.0 * PI) *
    MOTOR2_DIRECTION;

  // -----------------------------------------------
  // MOTOR SPEED LIMITING
  // Preserve the requested direction ratio.
  // -----------------------------------------------

  float largestSpeed =
    max(fabs(motorSpeed1), fabs(motorSpeed2));

  if (largestSpeed > MAX_MOTOR_SPEED) {

    float scale = MAX_MOTOR_SPEED / largestSpeed;

    motorSpeed1 *= scale;
    motorSpeed2 *= scale;
  }

  // -----------------------------------------------
  // COMMAND MOTORS
  // -----------------------------------------------

  if (reachable && signalValid && dt > 0) {

    stepper1.setSpeed(motorSpeed1);
    stepper2.setSpeed(motorSpeed2);

  }
  else {

    stepper1.setSpeed(0);
    stepper2.setSpeed(0);

  }

  stepper1.runSpeed();
  stepper2.runSpeed();

  // -----------------------------------------------
  // UPDATE POSITION
  // -----------------------------------------------

  updateJointAngles();

  calculateFK();

}
