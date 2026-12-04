// ============================================================
// LINE / BOUNDARY + TIMED TURN TEST
// ============================================================
//
// Tests:
// - left and right line sensors
// - boundary detection
// - reverse-until-clear behaviour
// - calibrated timed turns
// - strip shifting
//
// The final implementation does NOT use an IMU.
// ============================================================


#include "Config.h"
#include "MotorHandler.h"
#include "LineSensorHandler.h"
#include "TurnController.h"


// false:
// use thresholds already stored in Config.h.
//
// true:
// run interactive floor/tape calibration at startup.
const bool CALIBRATE_LINES_ON_BOOT = false;


// Direction of the FIRST U-turn.
//
// false = first turn RIGHT
// true  = first turn LEFT
const bool FIRST_TURN_IS_LEFT =
    FIRST_BOUNDARY_TURN_LEFT;


unsigned long runStartMs = 0;

unsigned int passCount = 0;

unsigned int stuckBackoffs = 0;

bool sweepReversed = false;


// ============================================================
// BASIC DELAY HELPER
// ============================================================

static void waitMs(
    unsigned long ms
) {

  delay(ms);
}


// ============================================================
// EMERGENCY STOP
// ============================================================

static bool emergencyStopPressed() {

  return (
      digitalRead(ESTOP_PIN) ==
      LOW
  );
}


// ============================================================
// HALT
// ============================================================

static void haltRobot(
    const char *reason
) {

  stopAllMotors();


  Serial.println();

  Serial.print(
      "*** STOPPED: "
  );

  Serial.println(
      reason
  );


  while (true) {

    delay(50);
  }
}


// ============================================================
// COUNTDOWN
// ============================================================

static void countdown(
    const char *message,
    int seconds
) {

  Serial.println();

  Serial.println(
      message
  );


  for (
      int s = seconds;
      s > 0;
      s--
  ) {

    Serial.print(
        "  "
    );

    Serial.print(
        s
    );

    Serial.println(
        "..."
    );


    waitMs(
        1000
    );
  }
}


// ============================================================
// SAMPLE LINE SENSORS
// ============================================================

static void sampleLines(
    unsigned long ms,
    int &left,
    int &right
) {

  long sumL = 0;

  long sumR = 0;

  int n = 0;


  unsigned long start =
      millis();


  while (
      millis() - start <
      ms
  ) {

    sumL +=
        lineSensorRawLeft();

    sumR +=
        lineSensorRawRight();

    n++;


    delay(5);
  }


  left =
      (n > 0) ?
      (int)(sumL / n) :
      0;


  right =
      (n > 0) ?
      (int)(sumR / n) :
      0;
}


// ============================================================
// LINE SENSOR CALIBRATION
// ============================================================

static void calibrateLines() {

  int floorL;
  int floorR;

  int tapeL;
  int tapeR;

  int dummy;


  Serial.println();

  Serial.println(
      "================================"
  );

  Serial.println(
      "LINE SENSOR CALIBRATION"
  );

  Serial.println(
      "================================"
  );


  countdown(
      "Put BOTH sensors over the plain FLOOR",
      5
  );


  sampleLines(
      1500,
      floorL,
      floorR
  );


  Serial.print(
      "Floor: left "
  );

  Serial.print(
      floorL
  );

  Serial.print(
      " | right "
  );

  Serial.println(
      floorR
  );


  countdown(
      "Put LEFT sensor over BLACK TAPE",
      5
  );


  sampleLines(
      1500,
      tapeL,
      dummy
  );


  Serial.print(
      "Tape left: "
  );

  Serial.println(
      tapeL
  );


  countdown(
      "Put RIGHT sensor over BLACK TAPE",
      5
  );


  sampleLines(
      1500,
      dummy,
      tapeR
  );


  Serial.print(
      "Tape right: "
  );

  Serial.println(
      tapeR
  );


  bool okL =
      lineSensorSetCalibration(
          LINE_SIDE_LEFT,
          floorL,
          tapeL
      );


  bool okR =
      lineSensorSetCalibration(
          LINE_SIDE_RIGHT,
          floorR,
          tapeR
      );


  Serial.println();


  Serial.print(
      "LEFT threshold "
  );

  Serial.print(
      lineSensorThresholdLeft()
  );

  Serial.print(
      lineSensorBoundaryIsHighLeft() ?
      " (tape HIGHER)" :
      " (tape LOWER)"
  );

  Serial.println(
      okL ?
      "" :
      " <-- FAILED"
  );


  Serial.print(
      "RIGHT threshold "
  );

  Serial.print(
      lineSensorThresholdRight()
  );

  Serial.print(
      lineSensorBoundaryIsHighRight() ?
      " (tape HIGHER)" :
      " (tape LOWER)"
  );

  Serial.println(
      okR ?
      "" :
      " <-- FAILED"
  );


  if (
      !okL ||
      !okR
  ) {

    haltRobot(
        "line calibration failed"
    );
  }


  Serial.println(
      "Copy these threshold values into Config.h if needed."
  );
}


// ============================================================
// SHIFT INTO NEXT STRIP
// ============================================================

static bool shiftIntoNextStrip() {

  unsigned long start =
      millis();


  driveForward(
      SHIFT_PWM
  );


  while (
      millis() - start <
      STRIP_SHIFT_MS
  ) {

    if (emergencyStopPressed()) {

      haltRobot(
          "emergency stop"
      );
    }


    LineSide side =
        LINE_SIDE_NONE;


    LineReadStatus status =
        lineSensorRead(
            &side
        );


    if (
        status ==
        LINE_READ_ERROR
    ) {

      haltRobot(
          "line sensor read error"
      );
    }


    // Ignore boundary briefly while leaving the previous tape.
    if (
        status ==
        LINE_BOUNDARY &&
        millis() - start >=
        SHIFT_BLIND_MS
    ) {

      stopAllMotors();


      Serial.print(
          "[SHIFT] boundary after "
      );

      Serial.print(
          millis() - start
      );

      Serial.print(
          " ms | triggered: "
      );

      Serial.print(
          lineSideText(side)
      );

      Serial.print(
          " | raw L "
      );

      Serial.print(
          lineSensorLastRawLeft()
      );

      Serial.print(
          " R "
      );

      Serial.println(
          lineSensorLastRawRight()
      );


      return false;
    }


    delay(5);
  }


  stopAllMotors();

  return true;
}


// ============================================================
// TIMED TURN WRAPPER
// ============================================================

static void doTurn(
    bool left,
    float degrees
) {

  TurnReport report =
      {0.0f, 0};


  TurnResult result =
      left ?
      turnLeft(
          degrees,
          &report
      ) :
      turnRight(
          degrees,
          &report
      );


  if (
      result !=
      TURN_OK
  ) {

    haltRobot(
        turnResultText(result)
    );
  }


  Serial.print(
      "[TURN] completed "
  );

  Serial.print(
      report.commandedDeg,
      1
  );

  Serial.print(
      " deg in "
  );

  Serial.print(
      report.motorOnMs
  );

  Serial.println(
      " ms"
  );


  waitMs(
      200
  );
}


// ============================================================
// BACK OFF FROM TAPE
// ============================================================

static void backOffFromTape() {

  unsigned long revStart =
      millis();


  bool cleared =
      false;


  driveReverse(
      BOUNDARY_REVERSE_PWM
  );


  while (
      millis() - revStart <
      BOUNDARY_CLEAR_MAX_MS
  ) {

    if (emergencyStopPressed()) {

      haltRobot(
          "emergency stop"
      );
    }


    if (
        millis() - revStart >=
        BOUNDARY_REVERSE_MS
    ) {

      LineReadStatus status =
          lineSensorRead();


      if (
          status ==
          LINE_READ_ERROR
      ) {

        haltRobot(
            "line sensor read error"
        );
      }


      if (
          status ==
          LINE_CLEAR
      ) {

        cleared = true;

        break;
      }
    }


    delay(5);
  }


  if (cleared) {

    // Motors are still reversing here.
    waitMs(
        BOUNDARY_CLEAR_EXTRA_MS
    );
  }


  stopAllMotors();


  Serial.print(
      "[BOUNDARY] reversed "
  );

  Serial.print(
      millis() - revStart
  );

  Serial.print(
      " ms | raw L "
  );

  Serial.print(
      lineSensorLastRawLeft()
  );

  Serial.print(
      " R "
  );

  Serial.println(
      lineSensorLastRawRight()
  );


  if (!cleared) {

    stuckBackoffs++;


    Serial.println(
        "[WARN] line sensors still report boundary after maximum reverse"
    );


    if (
        stuckBackoffs >= 3
    ) {

      haltRobot(
          "line sensors repeatedly failed to clear"
      );
    }
  }

  else {

    stuckBackoffs = 0;
  }
}


// ============================================================
// BOUNDARY RECOVERY
// ============================================================

static void performBoundaryRecovery(
    LineSide side
) {

  stopAllMotors();


  waitMs(
      100
  );


  Serial.println();

  Serial.print(
      "[BOUNDARY] pass "
  );

  Serial.print(
      passCount + 1
  );

  Serial.print(
      " | triggered: "
  );

  Serial.print(
      lineSideText(side)
  );

  Serial.print(
      " | raw L "
  );

  Serial.print(
      lineSensorLastRawLeft()
  );

  Serial.print(
      " R "
  );

  Serial.println(
      lineSensorLastRawRight()
  );


  // ----------------------------------------------------------
  // BACK AWAY FROM TAPE
  // ----------------------------------------------------------

  backOffFromTape();


  waitMs(
      100
  );


  // Alternate U-turn direction between clearing passes.
  bool toLeft =
      (
          (
              (passCount % 2 == 0) ==
              FIRST_TURN_IS_LEFT
          ) !=
          sweepReversed
      );


  // ----------------------------------------------------------
  // FIRST 90 DEGREE TURN
  // ----------------------------------------------------------

  doTurn(
      toLeft,
      90.0f
  );


  waitMs(
      100
  );


  // ----------------------------------------------------------
  // STRIP SHIFT
  // ----------------------------------------------------------

  if (!shiftIntoNextStrip()) {

    Serial.println(
        "[BOUNDARY] side arena edge reached during shift"
    );


    if (STOP_AT_ARENA_EDGE) {

      haltRobot(
          "RUN COMPLETE"
      );
    }


    // Back away from side boundary.
    backOffFromTape();


    // Reverse the sweep direction.
    sweepReversed =
        !sweepReversed;
  }


  waitMs(
      100
  );


  // ----------------------------------------------------------
  // SECOND 90 DEGREE TURN
  // ----------------------------------------------------------

  doTurn(
      toLeft,
      90.0f
  );


  waitMs(
      100
  );


  passCount++;
}


// ============================================================
// SETUP
// ============================================================

void setup() {

  // Motors off immediately after reset.
  motorBegin();


  Serial.begin(
      115200
  );


  waitMs(
      1500
  );


  Serial.println();

  Serial.println(
      "================================"
  );

  Serial.println(
      "LINE BOUNDARY + TIMED TURN TEST"
  );

  Serial.println(
      "================================"
  );


  analogReadResolution(
      12
  );


  pinMode(
      ESTOP_PIN,
      INPUT_PULLUP
  );


  lineSensorBegin();


  // Timed turn controller does not require calibration
  // or any external orientation sensor.
  if (!turnControllerBegin()) {

    haltRobot(
        "turn controller initialization failed"
    );
  }


  // E-stop can interrupt a timed turn.
  turnControllerSetAbortCheck(
      emergencyStopPressed
  );


  if (CALIBRATE_LINES_ON_BOOT) {

    calibrateLines();
  }


  countdown(
      "Place robot at the start of a strip. Starting in",
      5
  );


  runStartMs =
      millis();
}


// ============================================================
// LOOP
// ============================================================

void loop() {

  if (emergencyStopPressed()) {

    haltRobot(
        "emergency stop"
    );
  }


  if (
      millis() - runStartMs >=
      MAX_RUN_MS
  ) {

    haltRobot(
        "5-minute run limit reached"
    );
  }


  LineSide side =
      LINE_SIDE_NONE;


  LineReadStatus status =
      lineSensorRead(
          &side
      );


  if (
      status ==
      LINE_READ_ERROR
  ) {

    haltRobot(
        "line sensor read error"
    );
  }


  if (
      status ==
      LINE_BOUNDARY
  ) {

    performBoundaryRecovery(
        side
    );

    return;
  }


  driveForward(
      DRIVE_PWM
  );


  delay(5);
}