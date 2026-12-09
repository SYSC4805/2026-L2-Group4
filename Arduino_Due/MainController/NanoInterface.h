#pragma once
#include <Arduino.h>

// Header file for Nano Every interface functions

void nanoInterfaceBegin();

bool nanoLeftBlocked();

bool nanoRightBlocked();

bool nanoFrontBlocked();

bool nanoRearBlocked();

void nanoHeartbeatUpdate();

bool nanoHeartbeatHealthy();