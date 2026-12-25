// This is a test for DARM-MK2
// It is for controlling the cartesian position of the end effector.
// CH1 for the X axis and CH2 for the Y axis
//Homing position requirement. BOTH links should be positioned at absolute 0 (both links pointing straight to the right) before uploading the code.

#include <AccelStepper.h>

// MOTOR PINS
#define MOTOR1_DIR_PIN 2
#define MOTOR1_STEP_PIN 3
#define MOTOR2_DIR_PIN 4
#define MOTOR2_STEP_PIN 5

// RECEIVER PINS
#define CH1_RECEIVER_PIN 18
#define CH2_RECEIVER_PIN 19

// ROBOT SETTINGS
#define STEPS_PER_REVOLUTION 1600.0
#define L1 100.0
#define L2 100.0

// WORKSPACE LIMITS
#define MAX_RADIUS 180.0
#define MIN_RADIUS 20.0

// MOTOR SETTINGS
#define MAX_SPEED 1000
#define ACCELERATION 300

#define MOTOR1_DIRECTION 1
#define MOTOR2_DIRECTION 1
#define IK_BRANCH 1

// JOYSTICK SETTINGS
#define CENTER 1500
#define DEADZONE 25
#define JOYSTICK_RATE 70.0

// TARGET POSITION
float targetX = 175.0;
float targetY = 0.0;

// STEPPERS
AccelStepper stepper1(AccelStepper::DRIVER, MOTOR1_STEP_PIN, MOTOR1_DIR_PIN);
AccelStepper stepper2(AccelStepper::DRIVER, MOTOR2_STEP_PIN, MOTOR2_DIR_PIN);

// RECEIVER VARIABLES
volatile unsigned long ch1Start = 0, ch2Start = 0;
volatile unsigned long ch1Pulse = 1500, ch2Pulse = 1500;
volatile unsigned long ch1LastSignal = 0, ch2LastSignal = 0;

// RECEIVER INTERRUPTS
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

// FORWARD KINEMATICS
void forwardKinematics(float &x, float &y) {

  float theta1 = MOTOR1_DIRECTION *
    stepper1.currentPosition() * 2.0 * PI / STEPS_PER_REVOLUTION;

  float theta2 = MOTOR2_DIRECTION *
    stepper2.currentPosition() * 2.0 * PI / STEPS_PER_REVOLUTION;

  x = L1 * cos(theta1) + L2 * cos(theta2);
  y = L1 * sin(theta1) + L2 * sin(theta2);
}

// WORKSPACE LIMITING
void limitTarget() {

  float r = sqrt(targetX * targetX + targetY * targetY);

  if (r < 0.001) {
    targetX = MIN_RADIUS;
    targetY = 0;
    return;
  }

  if (r > MAX_RADIUS) {
    targetX *= MAX_RADIUS / r;
    targetY *= MAX_RADIUS / r;
  }

  if (r < MIN_RADIUS) {
    targetX *= MIN_RADIUS / r;
    targetY *= MIN_RADIUS / r;
  }
}

// INVERSE KINEMATICS
bool inverseKinematics(float x, float y) {

  float r = sqrt(x*x + y*y);

  if (r > L1 + L2 || r < fabs(L1 - L2) || r < 0.001)
    return false;

  float alpha = atan2(y, x);

  float beta = acos(constrain(
    (r*r + L1*L1 - L2*L2) / (2.0*r*L1), -1.0, 1.0));

  float gamma = acos(constrain(
    (r*r + L2*L2 - L1*L1) / (2.0*r*L2), -1.0, 1.0));

  // INDEPENDENT ABSOLUTE ANGLES
  float theta1 = alpha + IK_BRANCH * beta;
  float theta2 = alpha - IK_BRANCH * gamma;

  // CONVERT TO MOTOR STEPS
  long steps1 = MOTOR1_DIRECTION *
    theta1 * STEPS_PER_REVOLUTION / (2.0 * PI);

  long steps2 = MOTOR2_DIRECTION *
    theta2 * STEPS_PER_REVOLUTION / (2.0 * PI);

  stepper1.moveTo(steps1);
  stepper2.moveTo(steps2);

  return true;
}

// SETUP
void setup() {

  Serial.begin(9600);

  pinMode(CH1_RECEIVER_PIN, INPUT);
  pinMode(CH2_RECEIVER_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(CH1_RECEIVER_PIN),
                  CH1_interrupt, CHANGE);

  attachInterrupt(digitalPinToInterrupt(CH2_RECEIVER_PIN),
                  CH2_interrupt, CHANGE);

  stepper1.setMaxSpeed(MAX_SPEED);
  stepper2.setMaxSpeed(MAX_SPEED);

  stepper1.setAcceleration(ACCELERATION);
  stepper2.setAcceleration(ACCELERATION);
}

// MAIN LOOP
void loop() {

  unsigned long ch1, ch2, ch1Time, ch2Time;

  noInterrupts();
  ch1 = ch1Pulse;
  ch2 = ch2Pulse;
  ch1Time = ch1LastSignal;
  ch2Time = ch2LastSignal;
  interrupts();

  unsigned long now = millis();

  bool ch1Valid = ch1Time != 0 && now - ch1Time < 250;
  bool ch2Valid = ch2Time != 0 && now - ch2Time < 250;

  // JOYSTICK CONTROL
static unsigned long lastControl = 0;

if (now - lastControl >= 20) {

  float dt = (now - lastControl) / 1000.0;
  lastControl = now;

  int ch1Offset = (int)ch1 - CENTER;
  int ch2Offset = (int)ch2 - CENTER;

  float r = sqrt(targetX*targetX + targetY*targetY);

  // SINGULARITY SLOWDOWN
  float edgeFactor = constrain(
    min(MAX_RADIUS - r, r - MIN_RADIUS) / 20.0,
    0.35, 1.0
  );

  float speed = JOYSTICK_RATE * edgeFactor;

  // CHANNEL 1 (RIGHT/LEFT) CONTROLS X
  if (ch1Valid && abs(ch1Offset) > DEADZONE)
    targetX += (ch1Offset / 500.0) * speed * dt;

  // CHANNEL 2 (UP/DOWN) CONTROLS Y
  if (ch2Valid && abs(ch2Offset) > DEADZONE)
    targetY += (ch2Offset / 500.0) * speed * dt;

  limitTarget();
}

  // UPDATE IK
  static unsigned long lastIK = 0;

  if (now - lastIK >= 10) {
    lastIK = now;
    inverseKinematics(targetX, targetY);
  }

  // MOVE MOTORS
  stepper1.run();
  stepper2.run();

  // FORWARD KINEMATICS
  float x, y;
  forwardKinematics(x, y);

  // SERIAL MONITOR
  static unsigned long lastPrint = 0;

  // if (now - lastPrint >= 200) {
  //   lastPrint = now;

  //   Serial.print("Target X: ");
  //   Serial.print(targetX, 1);
  //   Serial.print(" | Target Y: ");
  //   Serial.print(targetY, 1);

  //   Serial.print(" || Actual X: ");
  //   Serial.print(x, 1);
  //   Serial.print(" | Actual Y: ");
  //   Serial.println(y, 1);
  // }
}