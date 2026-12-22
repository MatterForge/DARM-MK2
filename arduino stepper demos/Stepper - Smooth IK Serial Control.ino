
#include <AccelStepper.h>

// MOTOR PINS
#define MOTOR1_DIR_PIN 2
#define MOTOR1_STEP_PIN 3
#define MOTOR2_DIR_PIN 4
#define MOTOR2_STEP_PIN 5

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

// TARGET POSITION
float targetX = 150.0;
float targetY = 50.0;

// STEPPERS
AccelStepper stepper1(AccelStepper::DRIVER, MOTOR1_STEP_PIN, MOTOR1_DIR_PIN);
AccelStepper stepper2(AccelStepper::DRIVER, MOTOR2_STEP_PIN, MOTOR2_DIR_PIN);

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

// SERIAL INPUT
void readSerialInput() {

  if (Serial.available() > 0) {

    String input = Serial.readStringUntil('\n');

    float newX, newY;

    int commaIndex = input.indexOf(',');

    if (commaIndex == -1) {
      Serial.println("Invalid input. Use: X,Y");
      return;
    }

    newX = input.substring(0, commaIndex).toFloat();
    newY = input.substring(commaIndex + 1).toFloat();

    // UPDATE TARGET
    targetX = newX;
    targetY = newY;

    // CHECK WORKSPACE
    float r = sqrt(targetX * targetX + targetY * targetY);

    if (r > MAX_RADIUS || r < MIN_RADIUS) {
      Serial.println("Target outside workspace!");
      return;
    }

    // CALCULATE INVERSE KINEMATICS
    if (inverseKinematics(targetX, targetY)) {

      Serial.print("Moving to X: ");
      Serial.print(targetX);
      Serial.print(" Y: ");
      Serial.println(targetY);

    } else {

      Serial.println("Inverse kinematics failed!");

    }
  }
}

// SETUP
void setup() {

  Serial.begin(9600);

  Serial.setTimeout(50);

  stepper1.setMaxSpeed(MAX_SPEED);
  stepper2.setMaxSpeed(MAX_SPEED);

  stepper1.setAcceleration(ACCELERATION);
  stepper2.setAcceleration(ACCELERATION);

  // INITIAL POSITION
  inverseKinematics(targetX, targetY);

  Serial.println("Robot Arm Ready!");
  Serial.println("Enter coordinates as X,Y");
  Serial.println("Example: 150,50");
}

// MAIN LOOP
void loop() {

  // READ SERIAL INPUT
  readSerialInput();

  // MOVE MOTORS
  stepper1.run();
  stepper2.run();

  // FORWARD KINEMATICS
  float x, y;
  forwardKinematics(x, y);

  // PRINT ACTUAL POSITION
  static unsigned long lastPrint = 0;

  if (millis() - lastPrint >= 500) {

    lastPrint = millis();

    Serial.print("Actual X: ");
    Serial.print(x, 1);

    Serial.print(" | Actual Y: ");
    Serial.println(y, 1);
  }
}
