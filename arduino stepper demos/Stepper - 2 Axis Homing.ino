
#include <AccelStepper.h>

// MOTOR PINS
#define MOTOR1_DIR_PIN 2
#define MOTOR1_STEP_PIN 3
#define MOTOR2_DIR_PIN 4
#define MOTOR2_STEP_PIN 5

// RECEIVER PINS
#define CH1_RECEIVER_PIN 18
#define CH2_RECEIVER_PIN 19

// HOMING SWITCHES
#define MOTOR1_HOME_PIN 6
#define MOTOR2_HOME_PIN 7

// ROBOT SETTINGS
#define STEPS_PER_REVOLUTION 1600.0
#define L1 100.0
#define L2 100.0

// WORKSPACE
#define MAX_RADIUS 180.0
#define MIN_RADIUS 20.0

// MOTOR SETTINGS
#define MAX_SPEED 500
#define ACCELERATION 300

#define MOTOR1_DIRECTION 1
#define MOTOR2_DIRECTION 1
#define IK_BRANCH 1

// HOMING SETTINGS
#define HOME_FAST_SPEED 120
#define HOME_SLOW_SPEED 25
#define HOME_BACKOFF_SPEED 100
#define HOME_TIMEOUT 20000
#define BACKOFF_DEGREES 5.0

// HOMING ANGLES
#define MOTOR1_HOME_ANGLE 135.0
#define MOTOR2_HOME_ANGLE -175.0

// JOYSTICK SETTINGS
#define CENTER 1500
#define DEADZONE 25
#define JOYSTICK_RATE 70.0

// TARGET POSITION
float targetX = 0;
float targetY = 0;

// STEPPERS
AccelStepper stepper1(AccelStepper::DRIVER, MOTOR1_STEP_PIN, MOTOR1_DIR_PIN);
AccelStepper stepper2(AccelStepper::DRIVER, MOTOR2_STEP_PIN, MOTOR2_DIR_PIN);

// RECEIVER VARIABLES
volatile unsigned long ch1Start = 0, ch2Start = 0;
volatile unsigned long ch1Pulse = 1500, ch2Pulse = 1500;
volatile unsigned long ch1LastSignal = 0, ch2LastSignal = 0;

// SYSTEM STATE
bool robotReady = false;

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

// SWITCH CHECK
bool switchPressed(int pin) {
  if (digitalRead(pin) == LOW) {
    delay(15);
    return digitalRead(pin) == LOW;
  }
  return false;
}

// SEEK SWITCH
bool seekSwitch(AccelStepper &motor, int pin, int direction,
                float speed, unsigned long timeout) {

  motor.setSpeed(direction * speed);
  unsigned long start = millis();

  while (millis() - start < timeout) {
    motor.runSpeed();

    if (switchPressed(pin)) {
      motor.setSpeed(0);
      return true;
    }
  }

  motor.setSpeed(0);
  return false;
}

// HOME ONE MOTOR
bool homeMotor(AccelStepper &motor, int pin,
               float homeAngle, int motorDirection,
               int physicalHomeDirection) {

  long homeSteps = motorDirection *
    homeAngle * STEPS_PER_REVOLUTION / 360.0;

  int stepDirection = motorDirection * physicalHomeDirection;

  long backoffSteps = STEPS_PER_REVOLUTION *
    BACKOFF_DEGREES / 360.0;

  Serial.println("Searching for home switch...");

  // INITIAL APPROACH
  if (!seekSwitch(motor, pin, stepDirection,
                  HOME_FAST_SPEED, HOME_TIMEOUT)) {
    Serial.println("HOMING ERROR: Switch not found!");
    return false;
  }

  // ESTABLISH PROVISIONAL HOME POSITION
  motor.setCurrentPosition(homeSteps);

  // BACK OFF THE SWITCH
  motor.setMaxSpeed(HOME_BACKOFF_SPEED);
  motor.setAcceleration(150);

  motor.moveTo(homeSteps - stepDirection * backoffSteps);

  while (motor.distanceToGo() != 0)
    motor.run();

  if (digitalRead(pin) == LOW) {
    Serial.println("HOMING ERROR: Switch did not release!");
    return false;
  }

  // SLOW FINAL APPROACH
  if (!seekSwitch(motor, pin, stepDirection,
                  HOME_SLOW_SPEED, HOME_TIMEOUT)) {
    Serial.println("HOMING ERROR: Final approach failed!");
    return false;
  }

  // CALIBRATED HOME POSITION
  motor.setCurrentPosition(homeSteps);

  motor.setMaxSpeed(MAX_SPEED);
  motor.setAcceleration(ACCELERATION);

  Serial.println("Motor successfully homed.");
  return true;
}

// MOVE MOTOR 2 TO ZERO
bool moveMotor2ToZero() {

  Serial.println("Moving Link 2 to zero degrees...");

  stepper2.setMaxSpeed(150);
  stepper2.setAcceleration(100);
  stepper2.moveTo(0);

  unsigned long start = millis();

  while (stepper2.distanceToGo() != 0) {
    stepper2.run();

    if (millis() - start > 15000) {
      Serial.println("ERROR: Link 2 failed to reach zero!");
      return false;
    }
  }

  stepper2.setMaxSpeed(MAX_SPEED);
  stepper2.setAcceleration(ACCELERATION);

  return true;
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

  long steps1 = MOTOR1_DIRECTION *
    theta1 * STEPS_PER_REVOLUTION / (2.0 * PI);

  long steps2 = MOTOR2_DIRECTION *
    theta2 * STEPS_PER_REVOLUTION / (2.0 * PI);

  stepper1.moveTo(steps1);
  stepper2.moveTo(steps2);

  return true;
}

// STARTUP HOMING SEQUENCE
void startupHoming() {

  Serial.println();
  Serial.println("ROBOT STARTUP");
  Serial.println("Position Link 1 at -30 degrees or higher.");
  Serial.println("Send S through Serial Monitor to begin.");

  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      if (c == 'S' || c == 's') break;
    }
  }

  Serial.println("Starting homing sequence...");

  // HOME LINK 2 FIRST (NEGATIVE)
  if (!homeMotor(stepper2, MOTOR2_HOME_PIN,
                 MOTOR2_HOME_ANGLE, MOTOR2_DIRECTION, -1))
    while (true) {}

  // MOVE LINK 2 TO ZERO
  if (!moveMotor2ToZero())
    while (true) {}

  // HOME LINK 1 (POSITIVE)
  if (!homeMotor(stepper1, MOTOR1_HOME_PIN,
                 MOTOR1_HOME_ANGLE, MOTOR1_DIRECTION, 1))
    while (true) {}

  // RESTORE MOTOR SETTINGS
  stepper1.setMaxSpeed(MAX_SPEED);
  stepper2.setMaxSpeed(MAX_SPEED);

  stepper1.setAcceleration(ACCELERATION);
  stepper2.setAcceleration(ACCELERATION);

  // INITIAL TARGET = ACTUAL HOMED POSITION
  float theta1 = MOTOR1_HOME_ANGLE * PI / 180.0;

  targetX = L1 * cos(theta1) + L2;
  targetY = L1 * sin(theta1);

  // ENSURE NO UNNECESSARY STARTUP MOVEMENT
  stepper1.moveTo(stepper1.currentPosition());
  stepper2.moveTo(stepper2.currentPosition());

  robotReady = true;

  Serial.println("HOMING COMPLETE!");
  Serial.println("JOYSTICK ENABLED.");
}

// SETUP
void setup() {

  Serial.begin(9600);

  pinMode(CH1_RECEIVER_PIN, INPUT);
  pinMode(CH2_RECEIVER_PIN, INPUT);

  // NORMALLY OPEN SWITCHES TO GND
  pinMode(MOTOR1_HOME_PIN, INPUT_PULLUP);
  pinMode(MOTOR2_HOME_PIN, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(CH1_RECEIVER_PIN),
                  CH1_interrupt, CHANGE);

  attachInterrupt(digitalPinToInterrupt(CH2_RECEIVER_PIN),
                  CH2_interrupt, CHANGE);

  stepper1.setMaxSpeed(MAX_SPEED);
  stepper2.setMaxSpeed(MAX_SPEED);

  stepper1.setAcceleration(ACCELERATION);
  stepper2.setAcceleration(ACCELERATION);

  startupHoming();
}

// MAIN LOOP
void loop() {

  if (!robotReady) return;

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

    // CH1 RIGHT/LEFT CONTROLS X
    if (ch1Valid && abs(ch1Offset) > DEADZONE)
      targetX += (ch1Offset / 500.0) * speed * dt;

    // CH2 UP/DOWN CONTROLS Y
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

  if (now - lastPrint >= 200) {

    lastPrint = now;

    Serial.print("Target X: ");
    Serial.print(targetX, 1);

    Serial.print(" | Target Y: ");
    Serial.print(targetY, 1);

    Serial.print(" || Actual X: ");
    Serial.print(x, 1);

    Serial.print(" | Actual Y: ");
    Serial.println(y, 1);
  }
}
