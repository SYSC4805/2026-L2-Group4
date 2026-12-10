#include "MotorHandler.h"
#include "Config.h"

// Initialize the motor pins and stop all motors
void motorBegin() {
  pinMode(M1_DIR, OUTPUT);
  pinMode(M1_EN, OUTPUT);

  pinMode(M2_DIR, OUTPUT);
  pinMode(M2_EN, OUTPUT);

  pinMode(M3_DIR, OUTPUT);
  pinMode(M3_EN, OUTPUT);

  pinMode(M4_DIR, OUTPUT);
  pinMode(M4_EN, OUTPUT);

  stopAllMotors();
}

// Set the PWM value for all motors.
void setAllMotorPWM(uint8_t pwm) {
  analogWrite(M1_EN, pwm);
  analogWrite(M2_EN, pwm);
  analogWrite(M3_EN, pwm);
  analogWrite(M4_EN, pwm);
}

// Stop all motors by setting PWM to 0
void stopAllMotors() {
  setAllMotorPWM(0);
}

// Drive forward by setting motors to forward dirrection and turning on motors.
void driveForward(uint8_t pwm) {
  digitalWrite(M1_DIR, HIGH);
  digitalWrite(M2_DIR, HIGH);
  digitalWrite(M3_DIR, HIGH);
  digitalWrite(M4_DIR, HIGH);

  setAllMotorPWM(pwm);
}

// Drive reverse by setting motors to reverse dirrection and turning on motors.
void driveReverse(uint8_t pwm) {
  digitalWrite(M1_DIR, LOW);
  digitalWrite(M2_DIR, LOW);
  digitalWrite(M3_DIR, LOW);
  digitalWrite(M4_DIR, LOW);

  setAllMotorPWM(pwm);
}

// Verified turning pattern from motor testing

// Pivot left by setting left motors to reverse direction and right motors to forward direction (like a skid-steer). Then turning on motors.
void pivotLeft(uint8_t pwm) {
  digitalWrite(M1_DIR, HIGH);
  digitalWrite(M4_DIR, HIGH);
  digitalWrite(M2_DIR, LOW);
  digitalWrite(M3_DIR, LOW);

  setAllMotorPWM(pwm);
}

// Pivot right by setting right motors to reverse direction and left motors to forward direction (like a skid-steer). Then turning on motors.
void pivotRight(uint8_t pwm) {
  digitalWrite(M1_DIR, LOW);
  digitalWrite(M4_DIR, LOW);
  digitalWrite(M2_DIR, HIGH);
  digitalWrite(M3_DIR, HIGH);

  setAllMotorPWM(pwm);
}