#include "Config.h"
#include "MotorHandler.h"
#include "LineSensorHandler.h"
#include "BatteryHandler.h"
#include "RGBHandler.h"
#include "NanoInterface.h"
#include "SafetyHandler.h"

// Navigation settings
static const unsigned long RETRY_RESET_FORWARD_MS = 2000;
static const unsigned long SETTLE_MS = 100;
static const unsigned long OBSTACLE_REVERSE_MS = 350;
static const unsigned int MAX_BLOCKED_RETRIES = 5;
static const unsigned int MAX_TURN_RETRIES = 2;

// Robot state and timers
RobotState currentState = INITIALIZE;
unsigned long runStartedMs = 0;
unsigned long stateEnteredMs = 0;

// Movement phases within each robot state
enum MotionPhase { IDLE_PHASE, FORWARD_PHASE, HOLD_PHASE,
                   REVERSE_PHASE, EXTRA_REVERSE_PHASE,
                   BEFORE_TURN_PHASE, TURN_PHASE, AFTER_TURN_PHASE };
static MotionPhase phase = IDLE_PHASE;
static unsigned long phaseStartedMs = 0;
static unsigned long phaseDurationMs = 0;
static unsigned int blockedRetries = 0;
static bool turnLeft = false;
static bool boundaryTurn = false;

// Turn retries and estimated rotation
static unsigned int turnRetries = 0;
static long targetAngle = 0;
static long turnedAngle = 0;
static unsigned long turnBaseMs = 0;
static bool oppositeSideWasBlocked = false;

// Stop motors and switch states
static void enterState(RobotState next) {
  stopAllMotors();
  currentState = next;
  stateEnteredMs = millis();
  phase = IDLE_PHASE;
  rgbShowState(next);
}

// Stop the robot until reset
static void fault(const char *reason) {
  stopAllMotors();
  if (currentState != FAULT_SAFE_STOP) {
    Serial.println(reason);
    enterState(FAULT_SAFE_STOP);
  }
}

// Start a movement timer
static void setPhase(MotionPhase next, unsigned long duration) {
  phase = next;
  phaseStartedMs = millis();
  phaseDurationMs = duration;
}

// Check if the timer has finished
static bool phaseExpired() {
  return millis() - phaseStartedMs >= phaseDurationMs;
}

// Check emergency stop, heartbeat, battery and runtime
static bool safetyHealthy() {
  if (emergencyStopActive()) {
    fault("FAULT: emergency stop");
  } else if (!nanoHeartbeatHealthy()) {
    fault("FAULT: Nano heartbeat lost");
  } else if (batteryIsCritical()) {
    fault("FAULT: critical battery");
  } else if (millis() - runStartedMs >= MAX_RUN_MS) {
    fault("Run time limit reached; stopped until reset");
  } else if (batteryIsLow()) {
    Serial.println("WARNING: low battery; stopped until reset");
    enterState(LOW_BATTERY_WARNING);
  } else {
    return true;
  }
  return false;
}

// Start forward navigation
static void startForward() {
  enterState(PLOW_CLEAR);
  setPhase(FORWARD_PHASE, RETRY_RESET_FORWARD_MS);
  // Movement is commanded on the next loop, after sensor checks.
}

// Stop before boundary recovery
static void startBoundaryRecovery() {
  enterState(BOUNDARY_RECOVERY);
  boundaryTurn = true;
  if (++blockedRetries > MAX_BLOCKED_RETRIES) {
    fault("FAULT: repeated boundary or obstacle encounters");
    return;
  }
  setPhase(HOLD_PHASE, SETTLE_MS);
}

// Stop and wait for the obstacle
static void startObstacleRecovery() {
  enterState(AVOID_OBSTACLE);
  boundaryTurn = false;
  if (++blockedRetries > MAX_BLOCKED_RETRIES) {
    fault("FAULT: repeated blocked paths");
    return;
  }
  setPhase(HOLD_PHASE, OBSTACLE_HOLD_MS);
}

// Set up a random turn after reversing
static void prepareTurn(bool fromBoundary) {
  stopAllMotors();
  boundaryTurn = fromBoundary;
  turnRetries = 0;
  turnedAngle = 0;
  // Boundary: 120-180 degrees
  // Obstacle: 60-180 degrees
  targetAngle = boundaryTurn ? random(120, 181) : random(60, 181);
  setPhase(BEFORE_TURN_PHASE, SETTLE_MS);
}

// Choose a clear side and start the timed turn
static void updateTurn(LineReadStatus line) {
  // Stop if the boundary is detected during a turn
  if (line == LINE_BOUNDARY) {
    stopAllMotors();
    if (boundaryTurn) {
      fault("FAULT: boundary detected again during recovery turn");
    } else {
      startBoundaryRecovery();
    }
    return;
  }

  // Check both sides before pivoting
  if (phase == BEFORE_TURN_PHASE && phaseExpired()) {
    const bool leftBlocked = nanoLeftBlocked();
    const bool rightBlocked = nanoRightBlocked();

    if (leftBlocked && rightBlocked) {
      fault("FAULT: both sides blocked before turn");
      return;
    }
    if (nanoFrontBlocked() && nanoRearBlocked()) {
      fault("FAULT: front and rear blocked before turn");
      return;
    }

    // Turn away from the blocked side, or choose randomly
    if (leftBlocked) turnLeft = false;
    else if (rightBlocked) turnLeft = true;
    else if (turnRetries == 0) turnLeft = random(0, 2) == 0;

    oppositeSideWasBlocked = turnLeft ? rightBlocked : leftBlocked;
    turnBaseMs = turnLeft ? LEFT_90_TURN_MS : RIGHT_90_TURN_MS;
    if (turnBaseMs == 0) {
      fault("FAULT: invalid turn calibration");
      return;
    }

    // Account for any partial turn before changing direction
    const long remaining = targetAngle - (turnLeft ? turnedAngle : -turnedAngle);
    if (remaining <= 0) {
      setPhase(AFTER_TURN_PHASE, SETTLE_MS);
      return;
    }
    const unsigned long duration = (turnBaseMs * (unsigned long)remaining) / 90UL;
    if (duration == 0) {
      fault("FAULT: invalid turn duration");
      return;
    }
    Serial.print(turnLeft ? "[TURN] LEFT approx. " : "[TURN] RIGHT approx. ");
    Serial.println(remaining);
    setPhase(TURN_PHASE, duration);
    if (turnLeft) pivotLeft(TURN_PWM);
    else pivotRight(TURN_PWM);

  // Monitor side clearance throughout the turn
  } else if (phase == TURN_PHASE) {
    const bool leftBlocked = nanoLeftBlocked();
    const bool rightBlocked = nanoRightBlocked();
    const bool turningSideBlocked = turnLeft ? leftBlocked : rightBlocked;
    const bool oppositeSideBlocked = turnLeft ? rightBlocked : leftBlocked;

    if ((leftBlocked && rightBlocked) ||
        (nanoFrontBlocked() && nanoRearBlocked())) {
      fault("FAULT: no clear turning path");
      return;
    }

    // Stop and try the other direction if the turning side is blocked
    if (turningSideBlocked) {
      stopAllMotors();
      unsigned long elapsed = millis() - phaseStartedMs;
      if (elapsed > phaseDurationMs) elapsed = phaseDurationMs;
      const long partial = (long)((elapsed * 90UL) / turnBaseMs);
      turnedAngle += turnLeft ? partial : -partial;
      if (++turnRetries > MAX_TURN_RETRIES) {
        fault("FAULT: repeated blocked turns");
        return;
      }
      turnLeft = !turnLeft;
      setPhase(BEFORE_TURN_PHASE, SETTLE_MS);
      return;
    }

    // A new obstacle on the opposite side may hit the swinging rear
    if (oppositeSideBlocked && !oppositeSideWasBlocked) {
      fault("FAULT: obstacle on opposite side during turn");
      return;
    }
    oppositeSideWasBlocked = oppositeSideBlocked;

    // Stop when the turn timer expires
    if (phaseExpired()) {
      stopAllMotors();
      setPhase(AFTER_TURN_PHASE, SETTLE_MS);
    }
  // Resume navigation after turning
  } else if (phase == AFTER_TURN_PHASE && phaseExpired()) {
    enterState(SEARCH_NAVIGATE);
  }
}

// Reverse away from the boundary and turn
static void updateBoundary(LineReadStatus line) {
  // Check rear clearance before reversing
  if (phase == HOLD_PHASE && phaseExpired()) {
    if (nanoRearBlocked()) {
      fault("FAULT: rear blocked at boundary");
      return;
    }
    setPhase(REVERSE_PHASE, BOUNDARY_CLEAR_MAX_MS);
    driveReverse(BOUNDARY_REVERSE_PWM);
  // Reverse until the boundary clears
  } else if (phase == REVERSE_PHASE) {
    if (nanoRearBlocked()) {
      fault("FAULT: rear blocked during boundary reversal");
    } else if (line == LINE_CLEAR && millis() - phaseStartedMs >= BOUNDARY_REVERSE_MS) {
      setPhase(EXTRA_REVERSE_PHASE, BOUNDARY_CLEAR_EXTRA_MS);
    } else if (phaseExpired()) {
      fault("FAULT: boundary did not clear");
    }
  // Reverse slightly further to make room for the turn
  } else if (phase == EXTRA_REVERSE_PHASE) {
    if (nanoRearBlocked() || line == LINE_BOUNDARY) {
      fault("FAULT: unsafe extra boundary reversal");
    } else if (phaseExpired()) {
      prepareTurn(true);
    }
  // Perform the random turn
  } else if (phase == BEFORE_TURN_PHASE || phase == TURN_PHASE || phase == AFTER_TURN_PHASE) {
    updateTurn(line);
  }
}

// Handle front obstacles
static void updateObstacle(LineReadStatus line) {
  // Boundary recovery takes priority
  if (line == LINE_BOUNDARY) {
    startBoundaryRecovery();
    return;
  }
  if (phase == HOLD_PHASE && phaseExpired()) {
    // Continue forward if the obstacle clears, otherwise reverse
    if (!nanoFrontBlocked()) {
      enterState(SEARCH_NAVIGATE);
    } else if (nanoRearBlocked()) {
      fault("FAULT: no safe obstacle reversal");
    } else {
      setPhase(REVERSE_PHASE, OBSTACLE_REVERSE_MS);
      driveReverse(BOUNDARY_REVERSE_PWM);
    }
  // Check rear clearance while reversing
  } else if (phase == REVERSE_PHASE) {
    if (nanoRearBlocked()) {
      fault("FAULT: rear blocked during obstacle reversal");
    } else if (phaseExpired()) {
      prepareTurn(false);
    }
  // Perform the random turn
  } else if (phase == BEFORE_TURN_PHASE || phase == TURN_PHASE || phase == AFTER_TURN_PHASE) {
    updateTurn(line);
  }
}

// Initialize hardware
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  motorBegin();
  stopAllMotors();
  rgbBegin();
  lineSensorBegin();
  batteryBegin();
  nanoInterfaceBegin();
  safetyBegin();
  // Seed the random number generator
  randomSeed(micros());
  runStartedMs = millis();
  enterState(SEARCH_NAVIGATE);
}

// Main control loop
void loop() {
  nanoHeartbeatUpdate();
  rgbUpdateBlink();

  // Keep motors stopped until reset
  if (currentState == FAULT_SAFE_STOP || currentState == LOW_BATTERY_WARNING) {
    stopAllMotors();
    if (currentState == LOW_BATTERY_WARNING &&
        (emergencyStopActive() || !nanoHeartbeatHealthy() || batteryIsCritical())) {
      fault("FAULT: safety condition while stopped");
    }
    delay(5);
    return;
  }
  // Check safety conditions and boundary sensors
  if (!safetyHealthy()) return;

  const LineReadStatus line = lineSensorRead();
  if (line == LINE_READ_ERROR) {
    fault("FAULT: line sensor error");
    return;
  }

  switch (currentState) {
    // Check surroundings before moving
    case INITIALIZE:
    case SEARCH_NAVIGATE:
      if (line == LINE_BOUNDARY) startBoundaryRecovery();
      else if (nanoFrontBlocked()) startObstacleRecovery();
      else startForward();
      break;

    // Drive straight until an obstacle or boundary is detected
    case PLOW_CLEAR:
      if (phase == BEFORE_TURN_PHASE || phase == TURN_PHASE || phase == AFTER_TURN_PHASE) {
        updateTurn(line);
      } else if (line == LINE_BOUNDARY) {
        startBoundaryRecovery();
      } else if (nanoFrontBlocked()) {
        startObstacleRecovery();
      } else {
        // Reset retries after two seconds of forward movement
        if (phaseExpired()) blockedRetries = 0;
        driveForward(DRIVE_PWM);
      }
      break;

    // Reverse and turn away from the boundary
    case BOUNDARY_RECOVERY:
      updateBoundary(line);
      break;

    // Wait for or turn away from an obstacle
    case AVOID_OBSTACLE:
      updateObstacle(line);
      break;

    // Safety stop
    case LOW_BATTERY_WARNING:
    case FAULT_SAFE_STOP:
      stopAllMotors();
      break;

    // Handle unexpected states
    default:
      fault("FAULT: unknown robot state");
      break;
  }
  delay(5);
}
