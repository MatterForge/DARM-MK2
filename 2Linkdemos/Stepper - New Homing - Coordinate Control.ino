// Home start position doesn't matter. There are weird probnlems if the robot is already at the home position when homing starts. Both links should be moved to 0 absolute when unsure
// Seems to home fine from the home position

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
#define MOTOR2_BACKOFF_DEGREES 5.0

#define MOTOR2_HOME_RELATIVE_ANGLE 18.0


// =====================================================
// TARGET POSITION
// =====================================================

float targetX = 30.0;
float targetY = 70.0;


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
// COORDINATED MOVEMENT
// =====================================================

void moveMotorsTogether(long target1, long target2) {

  stepper1.moveTo(target1);
  stepper2.moveTo(target2);

  while (
    stepper1.distanceToGo() != 0 ||
    stepper2.distanceToGo() != 0
  ) {

    stepper1.run();
    stepper2.run();
  }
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

  long switchPosition = stepper2.currentPosition();

  Serial.print("M2 switch position: ");
  Serial.println(switchPosition);

  long backoffSteps = angleToSteps(
    MOTOR2_BACKOFF_DEGREES,
    -MOTOR2_HOME_DIRECTION
  );

  long backoffPosition = switchPosition + backoffSteps;

  Serial.println("M2 backing off...");

  stepper2.moveTo(backoffPosition);

  while (stepper2.distanceToGo() != 0) {
    stepper2.run();
  }

  delay(30);

  if (digitalRead(MOTOR2_HOME_PIN) == LOW) {
    Serial.println("M2 switch failed to release!");
    return false;
  }

  Serial.println("M2 backoff complete.");

  return true;
}


// =====================================================
// COORDINATED MOTOR 1 HOMING
// =====================================================

bool homeMotor1Coordinated() {

  Serial.println("Starting coordinated homing...");

  long startingPosition1 = stepper1.currentPosition();
  long startingPosition2 = stepper2.currentPosition();

  if (digitalRead(MOTOR1_HOME_PIN) == LOW) {
    Serial.println("M1 switch already pressed!");
    return false;
  }

  stepper1.setSpeed(
    MOTOR1_HOME_DIRECTION * HOME_SPEED
  );

  float motor1AngularDirection =
    MOTOR1_HOME_DIRECTION * MOTOR1_DIRECTION;

  float motor2StepDirection =
    motor1AngularDirection / MOTOR2_DIRECTION;

  stepper2.setSpeed(
    motor2StepDirection * HOME_SPEED
  );

  unsigned long startTime = millis();

  while (digitalRead(MOTOR1_HOME_PIN) == HIGH) {

    stepper1.runSpeed();
    stepper2.runSpeed();

    if (millis() - startTime > HOME_TIMEOUT) {
      Serial.println("M1 homing timeout!");
      return false;
    }

    if (
      abs(stepper1.currentPosition() - startingPosition1)
      >= HOME_MAX_TRAVEL_STEPS
    ) {
      Serial.println("M1 travel limit!");
      return false;
    }

    if (
      abs(stepper2.currentPosition() - startingPosition2)
      >= HOME_MAX_TRAVEL_STEPS
    ) {
      Serial.println("M2 coordinated travel limit!");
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

  long m2BackoffSteps = angleToSteps(
    MOTOR1_BACKOFF_DEGREES,
    MOTOR2_DIRECTION
  );

  long m2BackoffTarget =
    stepper2.currentPosition() - m2BackoffSteps;

  moveMotorsTogether(
    0,
    m2BackoffTarget
  );

  delay(30);

  if (digitalRead(MOTOR1_HOME_PIN) == LOW) {
    Serial.println("M1 switch failed to release!");
    return false;
  }

  stepper1.setCurrentPosition(0);

  Serial.println("M1 absolute reference established.");

  return true;
}


// =====================================================
// MOTOR 2 GLOBAL ZERO
// =====================================================

bool moveMotor2ToGlobalZero() {

  Serial.println("Moving M2 to global zero...");

  long targetSteps2 = angleToSteps(
    -MOTOR2_ANGLE_OFFSET,
    MOTOR2_DIRECTION
  );

  stepper2.moveTo(targetSteps2);

  while (stepper2.distanceToGo() != 0) {
    stepper2.run();
  }

  Serial.println("M2 global zero reached.");

  return true;
}


// =====================================================
// HOME BOTH MOTORS
// =====================================================

bool homeMotors() {

  Serial.println("Starting homing...");

  if (!homeMotor2()) {
    Serial.println("Homing failed: M2");
    return false;
  }

  delay(500);

  if (!homeMotor1Coordinated()) {
    Serial.println("Homing failed: M1");
    return false;
  }

  delay(300);

  if (!moveMotor2ToGlobalZero()) {
    Serial.println("M2 global zero calibration failed!");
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
// MOVE TO COORDINATE
// =====================================================

bool moveToCoordinate(float x, float y) {

  Serial.print("Moving to: ");
  Serial.print(x);
  Serial.print(", ");
  Serial.println(y);

  if (!inverseKinematics(x, y)) {

    Serial.println("IK FAILED! Invalid coordinate.");

    return false;
  }

  while (
    stepper1.distanceToGo() != 0 ||
    stepper2.distanceToGo() != 0
  ) {

    stepper1.run();
    stepper2.run();
  }

  targetX = x;
  targetY = y;

  Serial.println("Coordinate reached.");

  return true;
}


// =====================================================
// AUTOMATIC SQUARE PATH
// =====================================================

bool drawSquare() {

  Serial.println();
  Serial.println("==============================");
  Serial.println("STARTING COORDINATE PATH");
  Serial.println("==============================");

  if (!moveToCoordinate(120, 60)) return false;

  if (!moveToCoordinate(120, -60)) return false;

  if (!moveToCoordinate(60, -60)) return false;

  if (!moveToCoordinate(60, 60)) return false;

  if (!moveToCoordinate(30, 70)) return false;

  Serial.println();
  Serial.println("==============================");
  Serial.println("PATH COMPLETE!");
  Serial.println("RETURNED TO HOME: 30,70");
  Serial.println("==============================");

  return true;
}


// =====================================================
// WAIT FOR SERIAL COMMAND "1"
// =====================================================

bool waitForSerialStart() {

  Serial.println();
  Serial.println("==============================");
  Serial.println("ROBOT READY!");
  Serial.println("Type 1 and press SEND to start.");
  Serial.println("==============================");

  while (true) {

    if (Serial.available() > 0) {

      String input = Serial.readStringUntil('\n');

      input.trim();

      if (input == "1") {

        Serial.println("START COMMAND RECEIVED!");

        return true;
      }

      Serial.println("Invalid command.");
      Serial.println("Type 1 to start.");
    }
  }

  return false;
}


// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(9600);

  Serial.setTimeout(50);

  pinMode(MOTOR1_HOME_PIN, INPUT_PULLUP);
  pinMode(MOTOR2_HOME_PIN, INPUT_PULLUP);

  pinMode(START_BUTTON_PIN, INPUT_PULLUP);

  stepper1.setMaxSpeed(MAX_SPEED);
  stepper2.setMaxSpeed(MAX_SPEED);

  stepper1.setAcceleration(ACCELERATION);
  stepper2.setAcceleration(ACCELERATION);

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
  static bool pathComplete = false;

  // WAIT FOR START BUTTON AND HOME

  if (!homingComplete) {

    if (digitalRead(START_BUTTON_PIN) == LOW) {

      delay(30);

      if (digitalRead(START_BUTTON_PIN) == LOW) {

        Serial.println("Start button pressed.");

        while (digitalRead(START_BUTTON_PIN) == LOW) {
          delay(10);
        }

        Serial.println("Starting homing...");

        delay(500);

        if (homeMotors()) {

          homingComplete = true;

          Serial.println("HOMING SUCCESSFUL!");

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


  // WAIT FOR SERIAL START COMMAND

  if (!pathComplete) {

    waitForSerialStart();

    delay(500);

    if (drawSquare()) {

      pathComplete = true;

      Serial.println("ROBOT FINISHED.");

    } else {

      Serial.println("PATH FAILED!");

      while (true) {
        // Stop after path failure
      }
    }
  }
}