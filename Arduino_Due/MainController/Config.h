#pragma once
#include <Arduino.h>


// ============================================================
// VERIFIED MOTOR WIRING
// ============================================================

constexpr uint8_t M1_DIR = 3;
constexpr uint8_t M1_EN  = 4;

constexpr uint8_t M2_DIR = 6;
constexpr uint8_t M2_EN  = 5;

constexpr uint8_t M3_DIR = 7;
constexpr uint8_t M3_EN  = 8;

constexpr uint8_t M4_DIR = 10;
constexpr uint8_t M4_EN  = 9;


// ============================================================
// SYSTEM CONNECTIONS
// ============================================================

constexpr uint8_t RGB_R_PIN = 22;
constexpr uint8_t RGB_G_PIN = 23;
constexpr uint8_t RGB_B_PIN = 24;

constexpr uint8_t ESTOP_PIN = 25;


// Nano Every -> Arduino Due
constexpr uint8_t NANO_IR_LEFT_PIN   = 26;
constexpr uint8_t NANO_IR_RIGHT_PIN  = 27;
constexpr uint8_t NANO_FRONT_PIN     = 28;
constexpr uint8_t NANO_REAR_PIN      = 29;
constexpr uint8_t NANO_HEARTBEAT_PIN = 30;


// ============================================================
// DUE ANALOG SENSORS
// ============================================================

// Front line/boundary sensors
constexpr uint8_t LINE_RIGHT_PIN = A0;
constexpr uint8_t LINE_LEFT_PIN  = A1;

// Battery voltage divider
constexpr uint8_t BATTERY_PIN = A2;


// ============================================================
// MOTOR / NAVIGATION SETTINGS
// ============================================================

// Maximum available motor command
constexpr uint8_t MOTOR_PWM = 255;

// Normal forward-clearing speed.
//
// Verify experimentally that the physical robot remains
// at or below the project maximum speed of 30 cm/s.
constexpr uint8_t DRIVE_PWM = 150;


// ============================================================
// TIMED TURN SETTINGS
// ============================================================

// Final turning strategy:
// experimentally calibrated timed motor pivots.
//
// These values were previously measured at PWM 255.
// Recalibrate whenever battery, floor, loading, or wheel
// conditions change significantly.

constexpr uint8_t TURN_PWM = 255;

constexpr unsigned long LEFT_90_TURN_MS  = 1550;
constexpr unsigned long RIGHT_90_TURN_MS = 1300;

constexpr unsigned long TURN_180_MS = 3000;


// ============================================================
// BOUNDARY / STRIP SETTINGS
// ============================================================

constexpr uint8_t BOUNDARY_REVERSE_PWM = 200;
constexpr uint8_t SHIFT_PWM            = 200;

// Minimum reverse before checking whether tape is cleared.
constexpr unsigned long BOUNDARY_REVERSE_MS = 300;

// Maximum reverse period while trying to leave the tape.
constexpr unsigned long BOUNDARY_CLEAR_MAX_MS = 1200;

// Continue reversing slightly after both sensors read clear.
constexpr unsigned long BOUNDARY_CLEAR_EXTRA_MS = 300;

// During the beginning of the strip shift, ignore the line
// sensors so the tape that was just crossed does not
// immediately trigger another recovery.
constexpr unsigned long SHIFT_BLIND_MS = 400;

// false = recover and continue if the side arena edge is hit
// during a strip shift.
// true = treat the side arena edge as the end of the run.
constexpr bool STOP_AT_ARENA_EDGE = false;

// Timed forward movement between the two 90-degree turns.
//
// Calibrate this to approximately one effective plow width,
// with some overlap between adjacent clearing passes.
constexpr unsigned long STRIP_SHIFT_MS = 1100;

// Direction used for the first U-turn in the main controller.
// Subsequent passes alternate direction.
constexpr bool FIRST_BOUNDARY_TURN_LEFT = false;


// ============================================================
// OBSTACLE AVOIDANCE
// ============================================================

// Wait for a potentially moving obstacle to leave.
constexpr unsigned long OBSTACLE_HOLD_MS = 2000;

// Maximum time spent driving alongside an obstacle.
constexpr unsigned long OBSTACLE_BYPASS_TIMEOUT_MS = 3000;


// ============================================================
// PROJECT REQUIREMENTS
// ============================================================

constexpr unsigned long NANO_HEARTBEAT_TIMEOUT_MS = 2000;

constexpr unsigned long MAX_RUN_MS =
    5UL * 60UL * 1000UL;


// ============================================================
// BATTERY
// ============================================================

constexpr float LOW_BATTERY_V = 5.0f;

constexpr float CRITICAL_BATTERY_V = 4.7f;

constexpr float ADC_REF_V = 3.3f;
constexpr float ADC_MAX   = 4095.0f;

constexpr float BATTERY_R_TOP    = 10000.0f;
constexpr float BATTERY_R_BOTTOM = 10000.0f;


// ============================================================
// LINE SENSORS
// ============================================================

// Starting calibrated values.
//
// Left:
// floor ~3164, tape ~3964
//
// Right:
// floor ~3298, tape ~3994
//
// Recheck if sensor height, lighting, floor, or tape changes.

constexpr int DEFAULT_LINE_THRESHOLD_LEFT  = 3760;
constexpr int DEFAULT_LINE_THRESHOLD_RIGHT = 3820;

// true:
// black tape produces a higher ADC reading than the floor.
constexpr bool DEFAULT_LINE_BOUNDARY_IS_HIGH = true;

// Reject calibration if floor and tape readings are too close.
constexpr int LINE_MIN_SEPARATION = 300;

// ADC averaging and debounce.
constexpr uint8_t LINE_ADC_AVG  = 4;
constexpr uint8_t LINE_DEBOUNCE = 2;


// ============================================================
// RGB
// ============================================================

constexpr unsigned long RGB_BLINK_MS = 300;