#include "Config.h"

#include "MotorHandler.h"
#include "LineSensorHandler.h"
#include "BatteryHandler.h"
#include "RGBHandler.h"
#include "NanoInterface.h"
#include "SafetyHandler.h"


RobotState currentState = INITIALIZE;

unsigned long runStartedMs = 0;
unsigned long stateEnteredMs = 0;

// Boundary recovery alternates direction after each strip.
bool nextBoundaryTurnLeft =
    FIRST_BOUNDARY_TURN_LEFT;


// ============================================================
// STATE CONTROL
// ============================================================

static void enterState(RobotState next) {

  currentState = next;

  stateEnteredMs = millis();

  rgbShowState(next);

  if (
      next == AVOID_OBSTACLE ||
      next == LOW_BATTERY_WARNING ||
      next == FAULT_SAFE_STOP
  ) {
    stopAllMotors();
  }
}


// ============================================================
// MOTION SAFETY
// ============================================================

static bool motionSafetyHealthy() {

  nanoHeartbeatUpdate();

  if (emergencyStopActive()) {

    Serial.println(
        "FAULT: emergency stop during motion"
    );

    stopAllMotors();

    enterState(
        FAULT_SAFE_STOP
    );

    return false;
  }


  if (!nanoHeartbeatHealthy()) {

    Serial.println(
        "FAULT: Nano heartbeat lost during motion"
    );

    stopAllMotors();

    enterState(
        FAULT_SAFE_STOP
    );

    return false;
  }


  if (batteryIsCritical()) {

    Serial.println(
        "FAULT: critical battery during motion"
    );

    stopAllMotors();

    enterState(
        FAULT_SAFE_STOP
    );

    return false;
  }


  if (
      millis() - runStartedMs >=
      MAX_RUN_MS
  ) {

    Serial.println(
        "5-minute run limit reached"
    );

    stopAllMotors();

    enterState(
        FAULT_SAFE_STOP
    );

    return false;
  }


  return true;
}


// ============================================================
// SAFE TIMED MOTOR WAIT
// ============================================================

static bool timedMotionWait(
    unsigned long durationMs
) {

  unsigned long start =
      millis();

  while (
      millis() - start <
      durationMs
  ) {

    if (!motionSafetyHealthy()) {
      return false;
    }

    rgbUpdateBlink();

    delay(5);
  }

  return true;
}


// ============================================================
// TIMED TURNS
// ============================================================

static bool turnLeft90Timed() {

  Serial.println(
      "[TURN] LEFT 90"
  );

  pivotLeft(
      TURN_PWM
  );

  bool ok =
      timedMotionWait(
          LEFT_90_TURN_MS
      );

  stopAllMotors();

  return ok;
}


static bool turnRight90Timed() {

  Serial.println(
      "[TURN] RIGHT 90"
  );

  pivotRight(
      TURN_PWM
  );

  bool ok =
      timedMotionWait(
          RIGHT_90_TURN_MS
      );

  stopAllMotors();

  return ok;
}


// Optional timed 180-degree turn.
// The strip-clearing recovery below uses two 90-degree turns.
static bool turn180Timed(
    bool left
) {

  if (left) {
    pivotLeft(TURN_PWM);
  }
  else {
    pivotRight(TURN_PWM);
  }

  bool ok =
      timedMotionWait(
          TURN_180_MS
      );

  stopAllMotors();

  return ok;
}


// ============================================================
// REVERSE UNTIL BOUNDARY CLEARS
// ============================================================

static bool reverseUntilBoundaryClear() {

  if (nanoRearBlocked()) {

    Serial.println(
        "FAULT: rear path blocked"
    );

    enterState(
        FAULT_SAFE_STOP
    );

    return false;
  }


  Serial.println(
      "[BOUNDARY] reversing"
  );


  unsigned long start =
      millis();

  bool cleared = false;


  driveReverse(
      BOUNDARY_REVERSE_PWM
  );


  while (
      millis() - start <
      BOUNDARY_CLEAR_MAX_MS
  ) {

    if (!motionSafetyHealthy()) {

      stopAllMotors();

      return false;
    }


    // Stop reversing if an obstacle appears behind us.
    if (nanoRearBlocked()) {

      Serial.println(
          "FAULT: rear obstacle while reversing"
      );

      stopAllMotors();

      enterState(
          FAULT_SAFE_STOP
      );

      return false;
    }


    // Reverse at least the minimum configured period before
    // checking whether the line has cleared.
    if (
        millis() - start >=
        BOUNDARY_REVERSE_MS
    ) {

      LineReadStatus line =
          lineSensorRead();


      if (
          line ==
          LINE_READ_ERROR
      ) {

        Serial.println(
            "FAULT: line sensor error"
        );

        stopAllMotors();

        enterState(
            FAULT_SAFE_STOP
        );

        return false;
      }


      if (
          line ==
          LINE_CLEAR
      ) {

        cleared = true;

        break;
      }
    }


    delay(5);
  }


  if (!cleared) {

    Serial.println(
        "FAULT: boundary did not clear"
    );

    stopAllMotors();

    enterState(
        FAULT_SAFE_STOP
    );

    return false;
  }


  // Continue backwards slightly to provide margin from tape.
  if (
      !timedMotionWait(
          BOUNDARY_CLEAR_EXTRA_MS
      )
  ) {

    stopAllMotors();

    return false;
  }


  stopAllMotors();

  Serial.println(
      "[BOUNDARY] clear"
  );

  return true;
}


// ============================================================
// STRIP SHIFT
// ============================================================

static bool shiftIntoNextStrip() {

  Serial.println(
      "[BOUNDARY] strip shift"
  );

  unsigned long start =
      millis();


  driveForward(
      SHIFT_PWM
  );


  while (
      millis() - start <
      STRIP_SHIFT_MS
  ) {

    if (!motionSafetyHealthy()) {

      stopAllMotors();

      return false;
    }


    // Ignore the boundary sensors briefly after the first turn.
    if (
        millis() - start >=
        SHIFT_BLIND_MS
    ) {

      LineReadStatus line =
          lineSensorRead();


      if (
          line ==
          LINE_READ_ERROR
      ) {

        Serial.println(
            "FAULT: line sensor error during strip shift"
        );

        stopAllMotors();

        enterState(
            FAULT_SAFE_STOP
        );

        return false;
      }


      // Reaching tape while shifting means the side of the
      // arena has been reached.
      if (
          line ==
          LINE_BOUNDARY
      ) {

        Serial.println(
            "[BOUNDARY] arena edge encountered during strip shift"
        );

        stopAllMotors();

        return false;
      }
    }


    delay(5);
  }


  stopAllMotors();

  return true;
}


// ============================================================
// BOUNDARY RECOVERY
// ============================================================

static void performBoundaryRecovery() {

  stopAllMotors();

  delay(100);


  // ----------------------------------------------------------
  // 1. REVERSE UNTIL BLACK TAPE IS CLEARED
  // ----------------------------------------------------------

  if (!reverseUntilBoundaryClear()) {
    return;
  }


  delay(100);


  bool turnLeft =
      nextBoundaryTurnLeft;


  // ----------------------------------------------------------
  // 2. FIRST 90-DEGREE TURN
  // ----------------------------------------------------------

  bool firstTurnOk =
      turnLeft ?
      turnLeft90Timed() :
      turnRight90Timed();


  if (!firstTurnOk) {
    return;
  }


  delay(100);


  // ----------------------------------------------------------
  // 3. SHIFT INTO NEXT STRIP
  // ----------------------------------------------------------

  bool shiftComplete =
      shiftIntoNextStrip();


  if (!shiftComplete) {

    if (
        currentState ==
        FAULT_SAFE_STOP
    ) {
      return;
    }


    // We reached the outer side boundary of the arena.
    if (STOP_AT_ARENA_EDGE) {

      Serial.println(
          "Arena sweep complete"
      );

      enterState(
          FAULT_SAFE_STOP
      );

      return;
    }


    // Back away from the side boundary before completing
    // the U-turn.
    if (!reverseUntilBoundaryClear()) {
      return;
    }
  }


  delay(100);


  // ----------------------------------------------------------
  // 4. SECOND 90-DEGREE TURN
  // ----------------------------------------------------------

  bool secondTurnOk =
      turnLeft ?
      turnLeft90Timed() :
      turnRight90Timed();


  if (!secondTurnOk) {
    return;
  }


  stopAllMotors();


  // Alternate the U-turn direction for the next strip.
  nextBoundaryTurnLeft =
      !nextBoundaryTurnLeft;


  Serial.println(
      "[BOUNDARY] recovery complete"
  );
}


// ============================================================
// OBSTACLE AVOIDANCE
// ============================================================

static void performObstacleAvoidance() {

  stopAllMotors();


  Serial.println(
      "[OBSTACLE] detected"
  );


  // ----------------------------------------------------------
  // WAIT TWO SECONDS
  // ----------------------------------------------------------

  unsigned long holdStart =
      millis();


  while (
      millis() - holdStart <
      OBSTACLE_HOLD_MS
  ) {

    if (!motionSafetyHealthy()) {
      return;
    }

    delay(5);
  }


  // Moving obstacle left the path.
  if (!nanoFrontBlocked()) {

    Serial.println(
        "[OBSTACLE] path cleared during hold"
    );

    return;
  }


  // ----------------------------------------------------------
  // CHECK SIDE IR SENSORS
  // ----------------------------------------------------------

  bool leftClear =
      !nanoLeftBlocked();

  bool rightClear =
      !nanoRightBlocked();


  // ==========================================================
  // RIGHT SIDE CLEAR
  // ==========================================================

  if (rightClear) {

    Serial.println(
        "[OBSTACLE] avoiding right"
    );


    if (!turnRight90Timed()) {
      return;
    }


    driveForward(
        DRIVE_PWM
    );


    unsigned long start =
        millis();


    // After turning right, the original obstacle is
    // expected to be on the left side.
    while (nanoLeftBlocked()) {

      if (!motionSafetyHealthy()) {

        stopAllMotors();

        return;
      }


      if (
          millis() - start >
          OBSTACLE_BYPASS_TIMEOUT_MS
      ) {

        Serial.println(
            "FAULT: obstacle bypass timeout"
        );

        stopAllMotors();

        enterState(
            FAULT_SAFE_STOP
        );

        return;
      }


      delay(5);
    }


    stopAllMotors();

    delay(100);


    turnLeft90Timed();

    return;
  }


  // ==========================================================
  // LEFT SIDE CLEAR
  // ==========================================================

  if (leftClear) {

    Serial.println(
        "[OBSTACLE] avoiding left"
    );


    if (!turnLeft90Timed()) {
      return;
    }


    driveForward(
        DRIVE_PWM
    );


    unsigned long start =
        millis();


    // After turning left, the original obstacle is
    // expected to be on the right side.
    while (nanoRightBlocked()) {

      if (!motionSafetyHealthy()) {

        stopAllMotors();

        return;
      }


      if (
          millis() - start >
          OBSTACLE_BYPASS_TIMEOUT_MS
      ) {

        Serial.println(
            "FAULT: obstacle bypass timeout"
        );

        stopAllMotors();

        enterState(
            FAULT_SAFE_STOP
        );

        return;
      }


      delay(5);
    }


    stopAllMotors();

    delay(100);


    turnRight90Timed();

    return;
  }


  // ==========================================================
  // NO CLEAR SIDE
  // ==========================================================

  Serial.println(
      "FAULT: both obstacle-avoidance sides blocked"
  );

  enterState(
      FAULT_SAFE_STOP
  );
}


// ============================================================
// INITIALIZATION
// ============================================================

static bool initializeRobot() {

  stopAllMotors();

  // No IMU initialization or calibration required.

  Serial.println(
      "Robot initialization complete"
  );

  return true;
}


// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(
      115200
  );

  analogReadResolution(
      12
  );


  motorBegin();

  rgbBegin();

  lineSensorBegin();

  batteryBegin();

  nanoInterfaceBegin();

  safetyBegin();


  enterState(
      INITIALIZE
  );


  if (!initializeRobot()) {

    enterState(
        FAULT_SAFE_STOP
    );

    return;
  }


  runStartedMs =
      millis();


  enterState(
      SEARCH_NAVIGATE
  );
}


// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  nanoHeartbeatUpdate();

  rgbUpdateBlink();


  // ==========================================================
  // SAFETY CHECKS
  // ==========================================================

  if (emergencyStopActive()) {

    Serial.println(
        "FAULT: emergency stop"
    );

    enterState(
        FAULT_SAFE_STOP
    );
  }


  if (!nanoHeartbeatHealthy()) {

    Serial.println(
        "FAULT: Nano heartbeat lost"
    );

    enterState(
        FAULT_SAFE_STOP
    );
  }


  if (batteryIsCritical()) {

    Serial.println(
        "FAULT: critical battery"
    );

    enterState(
        FAULT_SAFE_STOP
    );
  }


  else if (
      batteryIsLow() &&
      currentState != LOW_BATTERY_WARNING &&
      currentState != FAULT_SAFE_STOP
  ) {

    Serial.println(
        "WARNING: low battery"
    );

    enterState(
        LOW_BATTERY_WARNING
    );
  }


  if (
      millis() - runStartedMs >=
      MAX_RUN_MS &&
      currentState != FAULT_SAFE_STOP
  ) {

    Serial.println(
        "5-minute run limit reached"
    );

    enterState(
        FAULT_SAFE_STOP
    );
  }


  // ==========================================================
  // STATE MACHINE
  // ==========================================================

  switch (currentState) {


    // --------------------------------------------------------
    // INITIALIZE
    // --------------------------------------------------------

    case INITIALIZE:

      if (initializeRobot()) {

        runStartedMs =
            millis();

        enterState(
            SEARCH_NAVIGATE
        );
      }

      else {

        enterState(
            FAULT_SAFE_STOP
        );
      }

      break;


    // --------------------------------------------------------
    // SEARCH / NAVIGATE
    // --------------------------------------------------------

    case SEARCH_NAVIGATE: {

      LineReadStatus line =
          lineSensorRead();


      if (
          line ==
          LINE_READ_ERROR
      ) {

        enterState(
            FAULT_SAFE_STOP
        );

        break;
      }


      if (
          line ==
          LINE_BOUNDARY
      ) {

        enterState(
            BOUNDARY_RECOVERY
        );

        break;
      }


      if (nanoFrontBlocked()) {

        enterState(
            AVOID_OBSTACLE
        );

        break;
      }


      enterState(
          PLOW_CLEAR
      );

      break;
    }


    // --------------------------------------------------------
    // PLOW / CLEAR
    // --------------------------------------------------------

    case PLOW_CLEAR: {

      LineReadStatus line =
          lineSensorRead();


      if (
          line ==
          LINE_READ_ERROR
      ) {

        enterState(
            FAULT_SAFE_STOP
        );

        break;
      }


      if (
          line ==
          LINE_BOUNDARY
      ) {

        enterState(
            BOUNDARY_RECOVERY
        );

        break;
      }


      if (nanoFrontBlocked()) {

        enterState(
            AVOID_OBSTACLE
        );

        break;
      }


      driveForward(
          DRIVE_PWM
      );

      break;
    }


    // --------------------------------------------------------
    // AVOID OBSTACLE
    // --------------------------------------------------------

    case AVOID_OBSTACLE:

      performObstacleAvoidance();


      if (
          currentState !=
          FAULT_SAFE_STOP
      ) {

        enterState(
            SEARCH_NAVIGATE
        );
      }

      break;


    // --------------------------------------------------------
    // BOUNDARY RECOVERY
    // --------------------------------------------------------

    case BOUNDARY_RECOVERY:

      performBoundaryRecovery();


      if (
          currentState !=
          FAULT_SAFE_STOP
      ) {

        enterState(
            SEARCH_NAVIGATE
        );
      }

      break;


    // --------------------------------------------------------
    // LOW BATTERY
    // --------------------------------------------------------

    case LOW_BATTERY_WARNING:

      stopAllMotors();


      if (batteryIsCritical()) {

        enterState(
            FAULT_SAFE_STOP
        );
      }


      else if (!batteryIsLow()) {

        enterState(
            INITIALIZE
        );
      }

      break;


    // --------------------------------------------------------
    // FAULT / SAFE STOP
    // --------------------------------------------------------

    case FAULT_SAFE_STOP:

      stopAllMotors();

      nanoHeartbeatUpdate();


      if (
          !emergencyStopActive() &&
          nanoHeartbeatHealthy() &&
          !batteryIsCritical()
      ) {

        delay(500);


        if (
            !emergencyStopActive() &&
            nanoHeartbeatHealthy() &&
            !batteryIsCritical()
        ) {

          safetyClearEmergencyStop();

          enterState(
              INITIALIZE
          );
        }
      }

      break;
  }


  delay(5);
}