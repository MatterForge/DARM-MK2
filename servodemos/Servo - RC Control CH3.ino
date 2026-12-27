//Servo control via CH3 with jitter control and smoothing


#include <Servo.h>

Servo myServo;

const int servoPin = 23;
const int receiverPin = 9;

// Servo movement limits
const int minAngle = 100;
const int maxAngle = 135;

// Jitter control settings
const int deadband = 3;       // Ignore changes smaller than 3 degrees
const float smoothing = 1; // Lower = smoother, slower movement

float currentAngle = 90;
float targetAngle = 90;

void setup() {
  myServo.attach(servoPin);
  pinMode(receiverPin, INPUT);

  myServo.write(90);

  Serial.begin(9600);
}

void loop() {

  // Read receiver PWM signal
  int receiverValue = pulseIn(receiverPin, HIGH, 25000);

  if (receiverValue >= 900 && receiverValue <= 2100) {

    // Map receiver input to servo limits
    int newAngle = map(
      receiverValue,
      1000, 2000,
      minAngle, maxAngle
    );

    newAngle = constrain(newAngle, minAngle, maxAngle);

    // Apply deadband
    if (abs(newAngle - targetAngle) > deadband) {
      targetAngle = newAngle;
    }
  }

  // Smooth servo movement
  currentAngle += (targetAngle - currentAngle) * smoothing;

  myServo.write((int)currentAngle);

  Serial.print("Target: ");
  Serial.print(targetAngle);
  Serial.print(" | Current: ");
  Serial.println(currentAngle);

  delay(10);
}
