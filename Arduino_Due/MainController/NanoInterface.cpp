#include "NanoInterface.h"
#include "Config.h"

// Variables to track the Nano Every heartbeat state and timing
static bool previousHeartbeat = LOW;
static unsigned long lastHeartbeatChangeMs = 0;

// Initialize the Nano Every interface pins and set the initial heartbeat state
void nanoInterfaceBegin() {
  pinMode(NANO_IR_LEFT_PIN, INPUT);
  pinMode(NANO_IR_RIGHT_PIN, INPUT);
  pinMode(NANO_FRONT_PIN, INPUT);
  pinMode(NANO_REAR_PIN, INPUT);
  pinMode(NANO_HEARTBEAT_PIN, INPUT);

  previousHeartbeat = digitalRead(NANO_HEARTBEAT_PIN);
  lastHeartbeatChangeMs = millis();
}

// Check if the left IR sensor is blocked (HIGH = blocked, LOW = clear)
bool nanoLeftBlocked() {
  return digitalRead(NANO_IR_LEFT_PIN) == HIGH;
}

// Check if the right IR sensor is blocked (HIGH = blocked, LOW = clear)
bool nanoRightBlocked() {
  return digitalRead(NANO_IR_RIGHT_PIN) == HIGH;
}

// Check if the front ultrasonic sensor is blocked (HIGH = blocked, LOW = clear)
bool nanoFrontBlocked() {
  return digitalRead(NANO_FRONT_PIN) == HIGH;
}

// Check if the rear rangefinder sensor is blocked (HIGH = blocked, LOW = clear)
bool nanoRearBlocked() {
  return digitalRead(NANO_REAR_PIN) == HIGH;
}

// Update the heartbeat state by reading the Nano Every heartbeat pin and recording the time of any change
void nanoHeartbeatUpdate() {
  bool now = digitalRead(NANO_HEARTBEAT_PIN);

  if (now != previousHeartbeat) {
    previousHeartbeat = now;
    lastHeartbeatChangeMs = millis();
  }
}

// Check if the Nano Every heartbeat is healthy by verifying that the time since the last heartbeat change is within the defined timeout period
bool nanoHeartbeatHealthy() {
  return (millis() - lastHeartbeatChangeMs) <= NANO_HEARTBEAT_TIMEOUT_MS;
}