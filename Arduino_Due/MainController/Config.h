#pragma once
#include <Arduino.h>

// Motor Wiring
constexpr uint8_t M1_DIR = 3;
constexpr uint8_t M1_EN  = 4;

constexpr uint8_t M2_DIR = 6;
constexpr uint8_t M2_EN  = 5;

constexpr uint8_t M3_DIR = 7;
constexpr uint8_t M3_EN  = 8;

constexpr uint8_t M4_DIR = 10;
constexpr uint8_t M4_EN  = 9;

// System Connections
constexpr uint8_t RGB_R_PIN = 22;
constexpr uint8_t RGB_G_PIN = 23;
constexpr uint8_t RGB_B_PIN = 24;

constexpr uint8_t ESTOP_PIN = 25;

// Nano Every -> Arduino Due Interrupt pins
constexpr uint8_t NANO_IR_LEFT_PIN   = 26;
constexpr uint8_t NANO_IR_RIGHT_PIN  = 27;
constexpr uint8_t NANO_FRONT_PIN     = 28;
constexpr uint8_t NANO_REAR_PIN      = 29;
constexpr uint8_t NANO_HEARTBEAT_PIN = 30;

// Front line/boundary sensors
constexpr uint8_t LINE_RIGHT_PIN = A0;
constexpr uint8_t LINE_LEFT_PIN  = A1;

// Battery voltage divider
constexpr uint8_t BATTERY_PIN = A2;

// Maximum available motor command
constexpr uint8_t MOTOR_PWM = 255;

// Normal forward-clearing speed.
constexpr uint8_t DRIVE_PWM = 200;

// Timed Turn Settings
constexpr uint8_t TURN_PWM = 255;

constexpr unsigned long LEFT_90_TURN_MS  = 1550;
constexpr unsigned long RIGHT_90_TURN_MS = 1300;

constexpr unsigned long TURN_180_MS = 3000;


// Strip Settings
constexpr uint8_t BOUNDARY_REVERSE_PWM = 200;
constexpr uint8_t SHIFT_PWM            = 200;

// Minimum reverse before checking whether tape is cleared.
constexpr unsigned long BOUNDARY_REVERSE_MS = 300;

// Maximum reverse period while trying to leave the tape.
constexpr unsigned long BOUNDARY_CLEAR_MAX_MS = 1200;

// Continue reversing slightly after both sensors read clear.
constexpr unsigned long BOUNDARY_CLEAR_EXTRA_MS = 300;

// Delay before triggering another line sensor reading after a shift. This is to avoid false readings from the tape that was just crossed.
constexpr unsigned long SHIFT_BLIND_MS = 400;

// False = recover and continue if the side arena edge is hit during a strip shift.
constexpr bool STOP_AT_ARENA_EDGE = false;

// Timed forward movement between the two 90-degree turns.
constexpr unsigned long STRIP_SHIFT_MS = 1100;

// Obstacle avoidance settings
constexpr unsigned long OBSTACLE_HOLD_MS = 2000;
constexpr unsigned long OBSTACLE_REVERSE_MS = 300;
constexpr unsigned long OBSTACLE_FRONT_CLEAR_MS = 150;
constexpr unsigned long OBSTACLE_TURN_TIMEOUT_MS = 2000;

// Project Requirements
constexpr unsigned long NANO_HEARTBEAT_TIMEOUT_MS = 2000;
constexpr unsigned long MAX_RUN_MS = 5UL * 60UL * 1000UL;

// Battery
constexpr float LOW_BATTERY_V = 5.0f;
constexpr float CRITICAL_BATTERY_V = 4.7f;

constexpr float ADC_REF_V = 3.3f;
constexpr float ADC_MAX   = 4095.0f;

constexpr float BATTERY_R_TOP    = 10000.0f;
constexpr float BATTERY_R_BOTTOM = 10000.0f;


// Line Sensor Settings
// Starting calibrated values:
// Left: floor ~3164, tape ~3964
// Right: floor ~3298, tape ~3994

constexpr int DEFAULT_LINE_THRESHOLD_LEFT  = 3760;
constexpr int DEFAULT_LINE_THRESHOLD_RIGHT = 3820;

// true: black tape produces a higher ADC reading than the floor.
constexpr bool DEFAULT_LINE_BOUNDARY_IS_HIGH = true;

// Reject calibration if floor and tape readings are too close.
constexpr int LINE_MIN_SEPARATION = 300;

// ADC averaging and debounce.
constexpr uint8_t LINE_ADC_AVG  = 4;
constexpr uint8_t LINE_DEBOUNCE = 2;

// RGB Blink Settings
constexpr unsigned long RGB_BLINK_MS = 300;
