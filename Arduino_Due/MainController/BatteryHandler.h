#pragma once
#include <Arduino.h>

// Header file for battery monitoring functions

void batteryBegin();

float batteryVoltage();

bool batteryIsLow();

bool batteryIsCritical();