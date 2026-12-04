#include "TurnController.h"

#include "Config.h"
#include "MotorHandler.h"


static bool (*abortCheck)() =
    nullptr;


// ============================================================
// ABORT CALLBACK
// ============================================================

void turnControllerSetAbortCheck(
    bool (*fn)()
) {

  abortCheck = fn;
}


// ============================================================
// INITIALIZATION
// ============================================================

bool turnControllerBegin() {

  motorBegin();

  stopAllMotors();


  Serial.println(
      "[TURN] timed turn controller initialized"
  );


  return true;
}


// ============================================================
// TIMED TURN EXECUTION
// ============================================================

static TurnResult runTimedTurn(
    bool left,
    unsigned long durationMs,
    float commandedDeg,
    TurnReport *report
) {

  unsigned long start =
      millis();


  if (left) {

    pivotLeft(
        TURN_PWM
    );
  }

  else {

    pivotRight(
        TURN_PWM
    );
  }


  while (
      millis() - start <
      durationMs
  ) {

    if (
        abortCheck &&
        abortCheck()
    ) {

      stopAllMotors();


      if (report) {

        report->commandedDeg =
            commandedDeg;

        report->motorOnMs =
            millis() - start;
      }


      return TURN_ABORTED;
    }


    delay(5);
  }


  stopAllMotors();


  if (report) {

    report->commandedDeg =
        commandedDeg;

    report->motorOnMs =
        millis() - start;
  }


  return TURN_OK;
}


// ============================================================
// LEFT TURN
// ============================================================

TurnResult turnLeft(
    float degrees,
    TurnReport *report
) {

  if (degrees <= 0.0f) {

    stopAllMotors();

    return TURN_OK;
  }


  unsigned long durationMs;


  if (
      degrees >= 179.0f &&
      degrees <= 181.0f
  ) {

    durationMs =
        TURN_180_MS;
  }

  else {

    durationMs =
        (unsigned long)(
            LEFT_90_TURN_MS *
            (degrees / 90.0f)
        );
  }


  Serial.print(
      "[TURN] LEFT "
  );

  Serial.print(
      degrees,
      1
  );

  Serial.print(
      " deg | "
  );

  Serial.print(
      durationMs
  );

  Serial.println(
      " ms"
  );


  return runTimedTurn(
      true,
      durationMs,
      degrees,
      report
  );
}


// ============================================================
// RIGHT TURN
// ============================================================

TurnResult turnRight(
    float degrees,
    TurnReport *report
) {

  if (degrees <= 0.0f) {

    stopAllMotors();

    return TURN_OK;
  }


  unsigned long durationMs;


  if (
      degrees >= 179.0f &&
      degrees <= 181.0f
  ) {

    durationMs =
        TURN_180_MS;
  }

  else {

    durationMs =
        (unsigned long)(
            RIGHT_90_TURN_MS *
            (degrees / 90.0f)
        );
  }


  Serial.print(
      "[TURN] RIGHT "
  );

  Serial.print(
      degrees,
      1
  );

  Serial.print(
      " deg | "
  );

  Serial.print(
      durationMs
  );

  Serial.println(
      " ms"
  );


  return runTimedTurn(
      false,
      durationMs,
      degrees,
      report
  );
}


// ============================================================
// 180 DEGREE TURN
// ============================================================

TurnResult turnAround(
    bool leftward,
    TurnReport *report
) {

  Serial.print(
      "[TURN] 180 deg "
  );

  Serial.println(
      leftward ?
      "LEFT" :
      "RIGHT"
  );


  return runTimedTurn(
      leftward,
      TURN_180_MS,
      180.0f,
      report
  );
}


// ============================================================
// RESULT TEXT
// ============================================================

const char* turnResultText(
    TurnResult result
) {

  switch (result) {

    case TURN_OK:
      return "OK";

    case TURN_ABORTED:
      return "ABORTED";

    default:
      return "UNKNOWN";
  }
}