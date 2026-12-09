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

// Set the PWM value for all motors. The PWM value is constrained to be between 0 and MOTOR_PWM (255).
void setAllMotorPWM(uint8_t pwm) {
  analogWrite(M1_EN, pwm);
  analogWrite(M2_EN, pwm);
  analogWrite(M3_EN, pwm);
  analogWrite(M4_EN, pwm);
}

// Stop all motors by setting their PWM values to 0
void stopAllMotors() {
  setAllMotorPWM(0);
}

// Drive the robot forward by setting all motors to move in the forward direction and applying the specified PWM value
void driveForward(uint8_t pwm) {
  digitalWrite(M1_DIR, HIGH);
  digitalWrite(M2_DIR, HIGH);
  digitalWrite(M3_DIR, HIGH);
  digitalWrite(M4_DIR, HIGH);

  setAllMotorPWM(pwm);
}

// Drive the robot in reverse by setting all motors to move in the reverse direction and applying the specified PWM value
void driveReverse(uint8_t pwm) {
  digitalWrite(M1_DIR, LOW);
  digitalWrite(M2_DIR, LOW);
  digitalWrite(M3_DIR, LOW);
  digitalWrite(M4_DIR, LOW);

  setAllMotorPWM(pwm);
}

// Pivot the robot to the left by setting the left motors to move in reverse and the right motors to move forward, applying the specified PWM value
void pivotLeft(uint8_t pwm) {
  // Verified turning pattern from motor testing
  digitalWrite(M1_DIR, HIGH);
  digitalWrite(M4_DIR, HIGH);

  digitalWrite(M2_DIR, LOW);
  digitalWrite(M3_DIR, LOW);

  setAllMotorPWM(pwm);
}

// Pivot the robot to the right by setting the left motors to move forward and the right motors to move in reverse, applying the specified PWM value
void pivotRight(uint8_t pwm) {
  digitalWrite(M1_DIR, LOW);
  digitalWrite(M4_DIR, LOW);

  digitalWrite(M2_DIR, HIGH);
  digitalWrite(M3_DIR, HIGH);

  setAllMotorPWM(pwm);
}