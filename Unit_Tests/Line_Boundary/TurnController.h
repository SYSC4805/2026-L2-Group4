#pragma once
#include <Arduino.h>


// ============================================================
// TIMED TURN CONTROLLER
// ============================================================
//
// Final turn implementation uses experimentally calibrated
// motor run-times.
//
// No IMU or encoder feedback is used.
// ============================================================


enum TurnResult : int8_t {

  TURN_OK = 0,

  TURN_ABORTED = 1
};


struct TurnReport {

  float commandedDeg;

  unsigned long motorOnMs;
};


// Initialize the motor subsystem.
bool turnControllerBegin();


// Optional safety callback.
//
// Return true to immediately abort a turn.
void turnControllerSetAbortCheck(
    bool (*fn)()
);


// Timed turns.
//
// For angles other than 90/180 degrees, the motor-on time
// is scaled proportionally from the calibrated 90-degree
// turn time.

TurnResult turnLeft(
    float degrees,
    TurnReport *report = nullptr
);


TurnResult turnRight(
    float degrees,
    TurnReport *report = nullptr
);


// 180-degree turn.
TurnResult turnAround(
    bool leftward = true,
    TurnReport *report = nullptr
);


const char* turnResultText(
    TurnResult result
);