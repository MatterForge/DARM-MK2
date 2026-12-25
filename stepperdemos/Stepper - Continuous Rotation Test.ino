// This is a basic stepper motor test for testing if a stepper motor is wired and stepping properly
// The code simply creates the stepper using AccelStepper, and the slowly rotates it.
// The code also reads the RC signal from channel 1 and prints the pulse width to the serial monitor for debugging purposes.

#include <AccelStepper.h>
 
// Define stepper pins
#define STEP_PIN 3      // Step pin
#define DIR_PIN 2       // Direction pin
 
// Microstepping control pins
#define MS1_PIN 7
#define MS2_PIN 6

const int receiverPin = 9;
 
// Steps per revolution for the motor
const float stepsPerRevolution = 200;
// Microstepping multiplier (1, 2, 4, 8, 16, or 32)
int microstepSetting = 2;
 
// AccelStepper instance in driver mode
AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);



void setup() {

  Serial.begin(9600);
  pinMode(receiverPin, INPUT);


  // Set microstepping pins as outputs
  pinMode(MS1_PIN, OUTPUT);
  pinMode(MS2_PIN, OUTPUT);
 
  // Set microstepping mode (adjust as needed: HIGH or LOW)
  digitalWrite(MS1_PIN, HIGH);  // Set to LOW or HIGH for desired microstep setting
  digitalWrite(MS2_PIN, LOW);  // Set to LOW or HIGH for desired microstep setting
 
  // Set the desired RPM and the max RPM
  float desiredRPM = 1500; // Set the desired speed in rpm (revolutions per minute)
  float MaxRPM = 2000; // Set max speed in rpm (revolutions per minute)
 
  // Calculate and set the desired and max speed in steps per second
  float speedStepsPerSec = (microstepSetting * stepsPerRevolution*desiredRPM) / 60.0;
  float Max_Speed_StepsPerSec = microstepSetting * stepsPerRevolution * MaxRPM / 60; // Specify max speed in steps/sec (converted from RPM)
  stepper.setMaxSpeed(Max_Speed_StepsPerSec);
  stepper.setSpeed(speedStepsPerSec);
}
 
void loop() {
  // Run the motor at constant speed
  
  stepper.runSpeed();
  unsigned long channel1 = pulseIn(receiverPin, HIGH, 25000);

  if (channel1 > 0) {
    Serial.print("Channel 1: ");
    Serial.print(channel1);
    Serial.println(" us");
  } else {
    Serial.println("No signal detected");
  }
}