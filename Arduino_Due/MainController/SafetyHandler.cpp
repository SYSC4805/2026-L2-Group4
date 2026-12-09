#include "SafetyHandler.h"
#include "Config.h"

// Variable to track whether the emergency stop has been latched due to a falling edge interrupt
static volatile bool emergencyLatched = false;

// Interrupt Service Routine (ISR) for the emergency stop pin
static void emergencyStopISR() {
  emergencyLatched = true;
}

// Initialize the emergency stop pin and set up the falling edge interrupt
void safetyBegin() {
  pinMode(ESTOP_PIN, INPUT_PULLUP);

  // Clear GPIO status collected before arming the falling-edge interrupt.
  (void)g_APinDescription[ESTOP_PIN].pPort->PIO_ISR;

  // Attach the interrupt to the emergency stop pin, triggering on a falling edge
  attachInterrupt(
    digitalPinToInterrupt(ESTOP_PIN), 
    emergencyStopISR, 
    FALLING
  );

  // A switch already held down at boot may not produce a falling edge.
  if (digitalRead(ESTOP_PIN) == LOW) {
    emergencyLatched = true;
  }
}

// Check if the emergency stop is active, either due to the latched state or the current pin reading
bool emergencyStopActive() {
  return (emergencyLatched || digitalRead(ESTOP_PIN) == LOW);
}

// Clear the latched emergency stop state if the emergency stop pin is currently high (not pressed)
void safetyClearEmergencyStop() {
  if (digitalRead(ESTOP_PIN) == HIGH) {
    emergencyLatched = false;
  }
}
