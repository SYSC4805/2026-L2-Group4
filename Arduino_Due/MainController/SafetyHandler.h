#pragma once
#include <Arduino.h>

// Header file for safety handler functions

void safetyBegin();

bool emergencyStopActive();

void safetyClearEmergencyStop();