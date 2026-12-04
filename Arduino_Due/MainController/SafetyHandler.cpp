#include "SafetyHandler.h"
#include "Config.h"

static volatile bool
    emergencyLatched = false;

static void emergencyStopISR() {
  emergencyLatched = true;
}

void safetyBegin() {
  pinMode(
      ESTOP_PIN,
      INPUT_PULLUP
  );

  // Clear GPIO status collected before arming the falling-edge interrupt.
  (void)g_APinDescription[ESTOP_PIN].pPort->PIO_ISR;

  attachInterrupt(
      digitalPinToInterrupt(
          ESTOP_PIN
      ),
      emergencyStopISR,
      FALLING
  );

  // A switch already held down at boot may not produce a falling edge.
  if (digitalRead(ESTOP_PIN) == LOW) {
    emergencyLatched = true;
  }
}

bool emergencyStopActive() {
  return (
      emergencyLatched ||
      digitalRead(ESTOP_PIN) == LOW
  );
}

void safetyClearEmergencyStop() {
  if (
      digitalRead(ESTOP_PIN) ==
      HIGH
  ) {
    emergencyLatched = false;
  }
}
