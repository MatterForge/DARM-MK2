// Home start position doesn't matter. There are weird probnlems if the robot is already at the home position when homing starts. Both links should be moved to 0 absolute when unsure
// Seems to home fine from the home position

#include <AccelStepper.h>

// PINS
#define M1_DIR 2
#define M1_STEP 3
#define M2_DIR 4
#define M2_STEP 5

#define M1_HOME 6
#define M2_HOME 7
#define START_BUTTON 8

// ROBOT GEOMETRY
#define STEPS_REV 1600.0
#define L1 100.0
#define L2 100.0

#define MAX_RADIUS 195.0
#define MIN_RADIUS 30.0

// MOVEMENT SETTINGS
#define MOVE_MAX_SPEED 60000
#define MOVE_ACCEL 30000

// HOMING SETTINGS
#define HOME_SPEED 150
#define HOME_ACCEL 100
#define HOME_TIMEOUT 15000
#define HOME_MAX_STEPS 2000

// MOTOR DIRECTIONS
#define M1_DIR_SIGN 1
#define M2_DIR_SIGN 1

#define M1_HOME_DIR 1
#define M2_HOME_DIR -1

#define IK_BRANCH 1

// ANGLE OFFSETS
#define M1_OFFSET 135.0
#define M2_OFFSET 0.0

// HOMING BACKOFF
#define M1_BACKOFF 5.0
#define M2_BACKOFF 5.0

// HOME COORDINATE
#define HOME_X 30.0
#define HOME_Y 70.0

// LINE MOVEMENT
#define LINE_STEP 0.0625

// STEPPERS
AccelStepper m1(AccelStepper::DRIVER, M1_STEP, M1_DIR);
AccelStepper m2(AccelStepper::DRIVER, M2_STEP, M2_DIR);


// EDITABLE PATH
struct Point {
  float x;
  float y;
};

Point path[] = {
  {60, 60},
  {180, 60},
  {180, -60},
  {60, -60},
  {60, 60}
};

const int PATH_LENGTH = sizeof(path) / sizeof(path[0]);

bool homingComplete = false;
bool pathComplete = false;


// ANGLE TO STEPS
long angleToSteps(float angle, int direction) {
  return direction * angle * STEPS_REV / 360.0;
}


// MOVE MOTORS TOGETHER
void moveMotors(long target1, long target2) {
  m1.moveTo(target1);
  m2.moveTo(target2);

  while (m1.distanceToGo() || m2.distanceToGo()) {
    m1.run();
    m2.run();
  }
}


// MOTOR 2 HOMING
bool homeM2() {
  Serial.println("Homing M2...");

  if (digitalRead(M2_HOME) == LOW) return false;

  long start = m2.currentPosition();

  m2.setSpeed(M2_HOME_DIR * HOME_SPEED);

  unsigned long timer = millis();

  while (digitalRead(M2_HOME) == HIGH) {
    m2.runSpeed();

    if (millis() - timer > HOME_TIMEOUT ||
        abs(m2.currentPosition() - start) >= HOME_MAX_STEPS)
      return false;
  }

  delay(20);

  if (digitalRead(M2_HOME) != LOW) return false;

  long backoff = angleToSteps(M2_BACKOFF, -M2_HOME_DIR);

  m2.setMaxSpeed(HOME_SPEED);
  m2.setAcceleration(HOME_ACCEL);

  m2.moveTo(m2.currentPosition() + backoff);

  while (m2.distanceToGo()) m2.run();

  delay(30);

  return digitalRead(M2_HOME) != LOW;
}


// MOTOR 1 COORDINATED HOMING
bool homeM1() {
  Serial.println("Homing M1...");

  if (digitalRead(M1_HOME) == LOW) return false;

  long start1 = m1.currentPosition();
  long start2 = m2.currentPosition();

  m1.setSpeed(M1_HOME_DIR * HOME_SPEED);

  float direction =
    M1_HOME_DIR * M1_DIR_SIGN / (float)M2_DIR_SIGN;

  m2.setSpeed(direction * HOME_SPEED);

  unsigned long timer = millis();

  while (digitalRead(M1_HOME) == HIGH) {
    m1.runSpeed();
    m2.runSpeed();

    if (millis() - timer > HOME_TIMEOUT ||
        abs(m1.currentPosition() - start1) >= HOME_MAX_STEPS ||
        abs(m2.currentPosition() - start2) >= HOME_MAX_STEPS)
      return false;
  }

  delay(20);

  if (digitalRead(M1_HOME) != LOW) return false;

  long backoff2 = angleToSteps(M2_BACKOFF, M2_DIR_SIGN);

  m1.setMaxSpeed(HOME_SPEED);
  m2.setMaxSpeed(HOME_SPEED);

  m1.setAcceleration(HOME_ACCEL);
  m2.setAcceleration(HOME_ACCEL);

  m1.setCurrentPosition(M1_HOME_DIR *
    angleToSteps(M1_BACKOFF, M1_DIR_SIGN));

  moveMotors(0, m2.currentPosition() - backoff2);

  delay(30);

  if (digitalRead(M1_HOME) == LOW) return false;

  m1.setCurrentPosition(0);

  return true;
}


// MOTOR 2 GLOBAL ZERO
bool moveM2ToZero() {
  m2.moveTo(angleToSteps(-M2_OFFSET, M2_DIR_SIGN));

  while (m2.distanceToGo()) m2.run();

  return true;
}


// HOME BOTH MOTORS
bool homeMotors() {
  Serial.println("Starting homing...");

  m1.setMaxSpeed(HOME_SPEED);
  m2.setMaxSpeed(HOME_SPEED);

  m1.setAcceleration(HOME_ACCEL);
  m2.setAcceleration(HOME_ACCEL);

  if (!homeM2()) return false;

  delay(500);

  if (!homeM1()) return false;

  delay(300);

  if (!moveM2ToZero()) return false;

  m1.setMaxSpeed(MOVE_MAX_SPEED);
  m2.setMaxSpeed(MOVE_MAX_SPEED);

  m1.setAcceleration(MOVE_ACCEL);
  m2.setAcceleration(MOVE_ACCEL);

  Serial.println("Homing complete!");

  return true;
}


// INVERSE KINEMATICS
bool inverseKinematics(float x, float y, long &steps1, long &steps2) {
  float r = sqrt(x * x + y * y);

  if (r > MAX_RADIUS || r < MIN_RADIUS ||
      r > L1 + L2 || r < fabs(L1 - L2) || r < 0.001)
    return false;

  float alpha = atan2(y, x);

  float beta = acos(constrain(
    (r * r + L1 * L1 - L2 * L2) / (2.0 * r * L1),
    -1.0, 1.0
  ));

  float gamma = acos(constrain(
    (r * r + L2 * L2 - L1 * L1) / (2.0 * r * L2),
    -1.0, 1.0
  ));

  float theta1 = alpha + IK_BRANCH * beta;
  float theta2 = alpha - IK_BRANCH * gamma;

  steps1 = M1_DIR_SIGN *
    (theta1 - M1_OFFSET * PI / 180.0) *
    STEPS_REV / (2.0 * PI);

  steps2 = M2_DIR_SIGN *
    (theta2 - M2_OFFSET * PI / 180.0) *
    STEPS_REV / (2.0 * PI);

  return true;
}


// CONTINUOUS STRAIGHT LINE MOVEMENT
bool moveStraight(float startX, float startY,
                  float endX, float endY) {

  float dx = endX - startX;
  float dy = endY - startY;

  float distance = sqrt(dx * dx + dy * dy);

  int segments = max(1, (int)ceil(distance / LINE_STEP));

  long previous1 = m1.currentPosition();
  long previous2 = m2.currentPosition();

  for (int i = 1; i <= segments; i++) {

    float t = (float)i / segments;

    float x = startX + dx * t;
    float y = startY + dy * t;

    long target1, target2;

    if (!inverseKinematics(x, y, target1, target2)) {
      Serial.println("IK FAILED!");
      return false;
    }

    // Set the next motor targets without waiting for the
    // previous interpolation point to finish.
    m1.moveTo(target1);
    m2.moveTo(target2);

    // Keep both motors running while advancing the trajectory.
    while (m1.distanceToGo() || m2.distanceToGo()) {
      m1.run();
      m2.run();
    }

    previous1 = target1;
    previous2 = target2;
  }

  return true;
}


// FOLLOW PATH
bool drawPath() {
  Serial.println("Starting path...");

  float currentX = HOME_X;
  float currentY = HOME_Y;

  for (int i = 0; i < PATH_LENGTH; i++) {

    Serial.print("Point ");
    Serial.println(i + 1);

    if (!moveStraight(
      currentX, currentY,
      path[i].x, path[i].y
    )) return false;

    currentX = path[i].x;
    currentY = path[i].y;
  }

  Serial.println("Returning home...");

  if (!moveStraight(
    currentX, currentY,
    HOME_X, HOME_Y
  )) return false;

  Serial.println("PATH COMPLETE!");

  return true;
}


// WAIT FOR START COMMAND
void waitForSerialStart() {
  Serial.println("Robot ready. Type 1 to start.");

  while (true) {
    if (Serial.available()) {
      String input = Serial.readStringUntil('\n');
      input.trim();

      if (input == "1") return;

      Serial.println("Invalid command.");
    }
  }
}


// SETUP
void setup() {
  Serial.begin(9600);
  Serial.setTimeout(50);

  pinMode(M1_HOME, INPUT_PULLUP);
  pinMode(M2_HOME, INPUT_PULLUP);
  pinMode(START_BUTTON, INPUT_PULLUP);

  m1.setMaxSpeed(HOME_SPEED);
  m2.setMaxSpeed(HOME_SPEED);

  m1.setAcceleration(HOME_ACCEL);
  m2.setAcceleration(HOME_ACCEL);

  m1.setCurrentPosition(0);
  m2.setCurrentPosition(0);

  Serial.println("ROBOT ARM INITIALIZED");
  Serial.println("Press START button to home.");
}


// MAIN LOOP
void loop() {

  if (!homingComplete) {

    if (digitalRead(START_BUTTON) == LOW) {
      delay(30);

      if (digitalRead(START_BUTTON) == LOW) {

        while (digitalRead(START_BUTTON) == LOW)
          delay(10);

        if (homeMotors()) {
          homingComplete = true;
          Serial.println("HOMING SUCCESSFUL!");
        }
        else {
          Serial.println("HOMING FAILED!");
          while (true);
        }
      }
    }

    return;
  }

  if (!pathComplete) {

    waitForSerialStart();

    if (drawPath()) {
      pathComplete = true;
      Serial.println("ROBOT FINISHED AT HOME.");
    }
    else {
      Serial.println("PATH FAILED!");
      while (true);
    }
  }
}