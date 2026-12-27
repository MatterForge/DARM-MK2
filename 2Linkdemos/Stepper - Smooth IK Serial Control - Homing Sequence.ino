//So long as link 1 and link 2 are set to zero degrees, the robot will home properly. The homing sequence will move link 2 first, then link 1.
//The robot will not move until the homing sequence is complete. The robot will not move if the homing sequence fails. 
//The robot can be controlled via serial commands in the format "X,Y" where X and Y are the target coordinates in mm. 
//The robot will not move to targets outside of its physical workspace. The robot will print its current position to the serial monitor every 500ms.
//Send commands in the format "X,Y" where X and Y are the target coordinates in mm. The robot will not move to targets outside of its physical workspace.
//The robot will print its current position to the serial monitor every 500ms.

#include <AccelStepper.h>

// =====================================================
// MOTOR PINS
// =====================================================

#define MOTOR1_DIR_PIN 2
#define MOTOR1_STEP_PIN 3

#define MOTOR2_DIR_PIN 4
#define MOTOR2_STEP_PIN 5


// =====================================================
// HOMING SWITCH PINS
// =====================================================

#define MOTOR1_HOME_PIN 6
#define MOTOR2_HOME_PIN 7

// START BUTTON
#define START_BUTTON_PIN 8


// =====================================================
// ROBOT GEOMETRY
// =====================================================

#define STEPS_PER_REVOLUTION 1600.0

#define L1 100.0
#define L2 100.0


// =====================================================
// PHYSICAL WORKSPACE
// =====================================================

#define MAX_RADIUS 180.0
#define MIN_RADIUS 30.0


// =====================================================
// MOTOR SETTINGS
// =====================================================

#define MAX_SPEED 1000
#define ACCELERATION 300

#define MOTOR1_DIRECTION 1
#define MOTOR2_DIRECTION 1

#define IK_BRANCH 1


// =====================================================
// ABSOLUTE ANGLE CALIBRATION
// =====================================================

#define MOTOR1_ANGLE_OFFSET 135.0
#define MOTOR2_ANGLE_OFFSET 0.0


// =====================================================
// HOMING DIRECTIONS
// =====================================================

#define MOTOR1_HOME_DIRECTION 1
#define MOTOR2_HOME_DIRECTION -1


// =====================================================
// HOMING SETTINGS
// =====================================================

#define HOME_SPEED 150.0

#define HOME_TIMEOUT 15000

#define HOME_MAX_TRAVEL_STEPS 2000


// =====================================================
// BACKOFF SETTINGS
// =====================================================

#define MOTOR1_BACKOFF_DEGREES 5.0


// =====================================================
// TARGET POSITION
// =====================================================

float targetX = 150.0;
float targetY = 50.0;


// =====================================================
// STEPPERS
// =====================================================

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


// =====================================================
// ANGLE TO STEPS
// =====================================================

long angleToSteps(float angle, int direction) {

  return direction *
    angle *
    STEPS_PER_REVOLUTION / 360.0;
}


// =====================================================
// MOTOR 2 HOMING
// =====================================================

bool homeMotor2() {

  Serial.println("Homing motor 2...");

  long startingPosition = stepper2.currentPosition();

  if (digitalRead(MOTOR2_HOME_PIN) == LOW) {
    Serial.println("M2 switch already pressed!");
    return false;
  }

  stepper2.setSpeed(
    MOTOR2_HOME_DIRECTION * HOME_SPEED
  );

  unsigned long startTime = millis();

  while (digitalRead(MOTOR2_HOME_PIN) == HIGH) {

    stepper2.runSpeed();

    if (millis() - startTime > HOME_TIMEOUT) {
      Serial.println("M2 homing timeout!");
      return false;
    }

    if (
      abs(stepper2.currentPosition() - startingPosition)
      >= HOME_MAX_TRAVEL_STEPS
    ) {
      Serial.println("M2 travel limit!");
      return false;
    }
  }

  delay(20);

  if (digitalRead(MOTOR2_HOME_PIN) != LOW) {
    Serial.println("M2 switch unstable!");
    return false;
  }

  long homingTravel =
    stepper2.currentPosition() - startingPosition;

  long returnPosition =
    stepper2.currentPosition() - homingTravel;

  Serial.println("M2 switch reached. Returning...");

  stepper2.moveTo(returnPosition);

  while (stepper2.distanceToGo() != 0) {
    stepper2.run();
  }

  delay(20);

  if (digitalRead(MOTOR2_HOME_PIN) == LOW) {
    Serial.println("M2 switch failed to release!");
    return false;
  }

  Serial.println("M2 complete.");

  return true;
}


// =====================================================
// MOTOR 1 HOMING
// =====================================================

bool homeMotor1() {

  Serial.println("Homing motor 1...");

  if (digitalRead(MOTOR1_HOME_PIN) == LOW) {
    Serial.println("M1 switch already pressed!");
    return false;
  }

  stepper1.setSpeed(
    MOTOR1_HOME_DIRECTION * HOME_SPEED
  );

  unsigned long startTime = millis();

  long startingPosition = stepper1.currentPosition();

  while (digitalRead(MOTOR1_HOME_PIN) == HIGH) {

    stepper1.runSpeed();

    if (millis() - startTime > HOME_TIMEOUT) {
      Serial.println("M1 homing timeout!");
      return false;
    }

    if (
      abs(stepper1.currentPosition() - startingPosition)
      >= HOME_MAX_TRAVEL_STEPS
    ) {
      Serial.println("M1 travel limit!");
      return false;
    }
  }

  delay(20);

  if (digitalRead(MOTOR1_HOME_PIN) != LOW) {
    Serial.println("M1 switch unstable!");
    return false;
  }

  long backoffSteps = angleToSteps(
    MOTOR1_BACKOFF_DEGREES,
    MOTOR1_DIRECTION
  );

  long referencePosition =
    MOTOR1_HOME_DIRECTION * backoffSteps;

  stepper1.setCurrentPosition(referencePosition);

  Serial.println("M1 backing off...");

  stepper1.moveTo(0);

  while (stepper1.distanceToGo() != 0) {
    stepper1.run();
  }

  delay(20);

  if (digitalRead(MOTOR1_HOME_PIN) == LOW) {
    Serial.println("M1 switch failed to release!");
    return false;
  }

  stepper1.setCurrentPosition(0);

  Serial.println("M1 complete.");

  return true;
}


// =====================================================
// HOME BOTH MOTORS
// =====================================================

bool homeMotors() {

  Serial.println("Starting homing...");

  // MOTOR 2 FIRST

  if (!homeMotor2()) {
    Serial.println("Homing failed: M2");
    return false;
  }

  delay(500);

  // MOTOR 1 SECOND

  if (!homeMotor1()) {
    Serial.println("Homing failed: M1");
    return false;
  }

  Serial.println("Homing complete!");

  return true;
}


// =====================================================
// FORWARD KINEMATICS
// =====================================================

void forwardKinematics(float &x, float &y) {

  float theta1 =
    (
      MOTOR1_DIRECTION *
      stepper1.currentPosition() *
      2.0 * PI / STEPS_PER_REVOLUTION
    )
    + MOTOR1_ANGLE_OFFSET * PI / 180.0;

  float theta2 =
    (
      MOTOR2_DIRECTION *
      stepper2.currentPosition() *
      2.0 * PI / STEPS_PER_REVOLUTION
    )
    + MOTOR2_ANGLE_OFFSET * PI / 180.0;

  x = L1 * cos(theta1) + L2 * cos(theta2);

  y = L1 * sin(theta1) + L2 * sin(theta2);
}


// =====================================================
// INVERSE KINEMATICS
// =====================================================

bool inverseKinematics(float x, float y) {

  float r = sqrt(x*x + y*y);

  if (
    r > MAX_RADIUS ||
    r < MIN_RADIUS ||
    r > L1 + L2 ||
    r < fabs(L1 - L2) ||
    r < 0.001
  ) {
    return false;
  }

  float alpha = atan2(y, x);

  float beta = acos(constrain(
    (r*r + L1*L1 - L2*L2) /
    (2.0*r*L1),
    -1.0,
    1.0
  ));

  float gamma = acos(constrain(
    (r*r + L2*L2 - L1*L1) /
    (2.0*r*L2),
    -1.0,
    1.0
  ));

  float theta1 = alpha + IK_BRANCH * beta;

  float theta2 = alpha - IK_BRANCH * gamma;

  float motorTheta1 =
    theta1 - MOTOR1_ANGLE_OFFSET * PI / 180.0;

  float motorTheta2 =
    theta2 - MOTOR2_ANGLE_OFFSET * PI / 180.0;

  long steps1 =
    MOTOR1_DIRECTION *
    motorTheta1 *
    STEPS_PER_REVOLUTION / (2.0 * PI);

  long steps2 =
    MOTOR2_DIRECTION *
    motorTheta2 *
    STEPS_PER_REVOLUTION / (2.0 * PI);

  stepper1.moveTo(steps1);

  stepper2.moveTo(steps2);

  return true;
}


// =====================================================
// SERIAL INPUT
// =====================================================

void readSerialInput() {

  if (Serial.available() > 0) {

    String input = Serial.readStringUntil('\n');

    input.trim();

    int commaIndex = input.indexOf(',');

    if (commaIndex == -1) {
      Serial.println("Use X,Y");
      return;
    }

    float newX =
      input.substring(0, commaIndex).toFloat();

    float newY =
      input.substring(commaIndex + 1).toFloat();

    float r = sqrt(newX * newX + newY * newY);

    if (r > MAX_RADIUS || r < MIN_RADIUS) {
      Serial.println("Target outside workspace!");
      return;
    }

    if (inverseKinematics(newX, newY)) {

      targetX = newX;
      targetY = newY;

      Serial.print("Target: ");
      Serial.print(targetX);
      Serial.print(", ");
      Serial.println(targetY);

    } else {

      Serial.println("IK failed!");
    }
  }
}


// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(9600);

  Serial.setTimeout(50);

  pinMode(MOTOR1_HOME_PIN, INPUT_PULLUP);
  pinMode(MOTOR2_HOME_PIN, INPUT_PULLUP);

  // PUSH BUTTON

  pinMode(START_BUTTON_PIN, INPUT_PULLUP);

  // MOTOR SETTINGS

  stepper1.setMaxSpeed(MAX_SPEED);
  stepper2.setMaxSpeed(MAX_SPEED);

  stepper1.setAcceleration(ACCELERATION);
  stepper2.setAcceleration(ACCELERATION);

  // INITIAL POSITIONS

  stepper1.setCurrentPosition(0);
  stepper2.setCurrentPosition(0);

  Serial.println();
  Serial.println("================================");
  Serial.println("ROBOT ARM INITIALIZED");
  Serial.println("================================");

  Serial.println("Position both links at zero degrees.");
  Serial.println("Press START button on pin 8 to home.");

}


// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  static bool homingComplete = false;

  // WAIT FOR PUSH BUTTON

  if (!homingComplete) {

    if (digitalRead(START_BUTTON_PIN) == LOW) {

      delay(30);

      // BUTTON DEBOUNCE

      if (digitalRead(START_BUTTON_PIN) == LOW) {

        Serial.println("Start button pressed.");

        // WAIT FOR BUTTON RELEASE

        while (digitalRead(START_BUTTON_PIN) == LOW) {
          delay(10);
        }

        Serial.println("Starting homing...");

        delay(500);

        if (homeMotors()) {

          homingComplete = true;

          Serial.println("ROBOT READY!");
          Serial.println("Enter coordinates as X,Y");
          Serial.println("Example: 100,100");

        } else {

          Serial.println("HOMING FAILED. ROBOT DISABLED.");

          while (true) {
            // Manual reset required
          }
        }
      }
    }

    return;
  }

  // READ COORDINATE COMMANDS

  readSerialInput();

  // MOVE MOTORS

  stepper1.run();
  stepper2.run();

  // CALCULATE ACTUAL POSITION

  float x, y;

  forwardKinematics(x, y);

  // PRINT POSITION

  static unsigned long lastPrint = 0;

  if (millis() - lastPrint >= 500) {

    lastPrint = millis();

    Serial.print("X: ");
    Serial.print(x, 1);

    Serial.print(" mm | Y: ");
    Serial.print(y, 1);

    Serial.println(" mm");
  }
}
