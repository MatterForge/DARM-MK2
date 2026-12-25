//This is a test for a stepper motor and RC control signal interrupt. 
//Ch1 controls the motor and the code uses interrupts to read the RC signal. The motor will stop if the RC signal is lost for more than 250ms.
//The code uses AccelStepper library to control the stepper motor. The motor speed is mapped from the RC signal pulse width (1000-2000us) to a speed range (-1000 to 1000 steps/sec).
//A deadband is implemented around the center position (1470-1530us) to prevent jitter when the joystick is near the center.
//The code also prints the RC signal pulse width to the serial monitor for debugging purposes.

#include <AccelStepper.h>

#define STEP_PIN 3
#define DIR_PIN 2

#define RECEIVER_PIN 18


AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

volatile unsigned long pulseStart = 0;
volatile unsigned long receiverPulse = 1500;

unsigned long lastSignalTime = 0;

void receiverInterrupt() {
  if (digitalRead(RECEIVER_PIN) == HIGH) {
    pulseStart = micros();
  } else {
    receiverPulse = micros() - pulseStart;
    lastSignalTime = millis();
  }
}

void setup() {
  Serial.begin(9600);

  pinMode(RECEIVER_PIN, INPUT);

  attachInterrupt(
    digitalPinToInterrupt(RECEIVER_PIN),
    receiverInterrupt,
    CHANGE
  );

  stepper.setMaxSpeed(1000);
}

void loop() {

  unsigned long channel1;
  unsigned long signalTime;

  noInterrupts();
  channel1 = receiverPulse;
  signalTime = lastSignalTime;
  interrupts();

  float motorSpeed = 0;

  // Stop if RC signal is lost
  if (millis() - signalTime < 250) {

    // Joystick deadband
    if (channel1 > 1470 && channel1 < 1530) {
      motorSpeed = 0;
    } else {
      motorSpeed = map(channel1, 1000, 2000, -1000, 1000);
      motorSpeed = constrain(motorSpeed, -1000, 1000);
    }
  }

  stepper.setSpeed(motorSpeed);
  stepper.runSpeed();
}