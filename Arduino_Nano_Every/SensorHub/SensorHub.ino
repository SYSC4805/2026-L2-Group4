#include <Wire.h>
#include <VL53L1X.h>
#include <avr/wdt.h>

// Obstacle alerts to the Due are HIGH while blocked and LOW while clear.
// IR Sensors
const int IR_PIN_1 = 12;
const int LEFT_ALERT_PIN = 2;

const int IR_PIN_2 = 14;
const int RIGHT_ALERT_PIN = 3;

// Ultrasonic Sensor
const int US_TRIG_PIN = 7;
const int US_ECHO_PIN = 8;
const unsigned long US_TIMEOUT_US = 50000;
const unsigned long US_INTERVAL_US = 60000;
const int FRONT_ALERT_PIN = 4;

// Ultrasonic Timer Variables
volatile unsigned long echoStart = 0;
volatile unsigned long echoWidth = 0;
volatile bool echoRising = false;
volatile bool echoReady = false;
volatile bool echoWait = false;
unsigned long lastTrigger = 0;
unsigned long lastPrint = 0;
float ultrasonicDistance = -1.0;

// Range Finder Sensor
const int RF_SDA = 18;
const int RF_SCL = 19;
const int REAR_ALERT_PIN = 5;
VL53L1X rfSensor;

// Heartbeat
const int HEARTBEAT_OUT_PIN = 6;
const unsigned long HEARTBEAT_INTERVAL_MS = 100;

unsigned long lastHeartbeatToggleMs = 0;
bool heartbeatHigh = false;

void sendHeartbeat() {
  const unsigned long now = millis();
  if (now - lastHeartbeatToggleMs >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeatToggleMs = now;
    heartbeatHigh = !heartbeatHigh;
    digitalWrite(HEARTBEAT_OUT_PIN, heartbeatHigh ? HIGH : LOW);
  }
}

void ultrasonicISR(){
  if (!echoWait) return;
  
  if (digitalRead(US_ECHO_PIN) == HIGH) {
    echoStart = micros();
    echoRising = true;
  }
  else if (echoRising) {
    echoWidth = micros() - echoStart;
    echoReady = true;
    echoWait = false;
    echoRising = false;
  }
}

// Non-blocking ultrasonic measurement
void updateUltrasonic() {
  unsigned long now = micros();

  // Handle completed measurement
  if (echoReady) {
    noInterrupts();
    unsigned long width = echoWidth;
    echoReady = false;
    interrupts();
    ultrasonicDistance = width * 0.0343 / 2.0;
  }

  // Watchdog: check for timeout
  if (echoWait && now - lastTrigger >= US_TIMEOUT_US) {
    noInterrupts();
    echoWait = false;
    echoRising = false;
    interrupts();
    ultrasonicDistance = -1.0;
  }

  // Start measurement every 60 ms
  if (now - lastTrigger >= US_INTERVAL_US) {
    lastTrigger = now;
    noInterrupts();
    echoWait = true;
    echoRising = false;
    interrupts();
    digitalWrite(US_TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(US_TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(US_TRIG_PIN, LOW);
  }
}

void setup() {
  Serial.begin(9600); // Initialize serial monitor
  wdt_enable(WDT_PERIOD_2KCLK_gc);

  // Initialize heartbeat
  pinMode(HEARTBEAT_OUT_PIN, OUTPUT);
  digitalWrite(HEARTBEAT_OUT_PIN, LOW);

  // IR Sensors (Digital Pins)
  pinMode(IR_PIN_1, INPUT); // IR #1 Out
  pinMode(LEFT_ALERT_PIN, OUTPUT);
  digitalWrite(LEFT_ALERT_PIN, LOW);

  pinMode(IR_PIN_2, INPUT); // IR #2 Out
  pinMode(RIGHT_ALERT_PIN, OUTPUT);
  digitalWrite(RIGHT_ALERT_PIN, LOW);

  // Ultrasonic Sensor
  pinMode(US_TRIG_PIN, OUTPUT);
  pinMode(US_ECHO_PIN, INPUT);
  digitalWrite(US_TRIG_PIN, LOW);

  pinMode(FRONT_ALERT_PIN, OUTPUT);
  digitalWrite(FRONT_ALERT_PIN, LOW);

  attachInterrupt(digitalPinToInterrupt(US_ECHO_PIN), ultrasonicISR, CHANGE);

  // Rangefinder Sensor
  Wire.begin();
  Wire.setClock(400000); // use 400 kHz I2C
  pinMode(REAR_ALERT_PIN, OUTPUT);
  digitalWrite(REAR_ALERT_PIN, LOW);

  rfSensor.setTimeout(500);
  if (!rfSensor.init()){
    Serial.println("Failed to detect and initialize sensor!");
    while (1);
  }

  rfSensor.setDistanceMode(VL53L1X::Short);
  rfSensor.setMeasurementTimingBudget(30000);
  rfSensor.startContinuous(500);
}

void loop() {
  updateUltrasonic();

  // The Due polls these pins for the current obstacle state.
  const bool ir1Blocked = digitalRead(IR_PIN_1) == LOW;
  const bool ir2Blocked = digitalRead(IR_PIN_2) == LOW;
  const bool frontBlocked =
      ultrasonicDistance > 0.0f && ultrasonicDistance <= 40.0f;
  digitalWrite(LEFT_ALERT_PIN, ir1Blocked ? HIGH : LOW);
  digitalWrite(RIGHT_ALERT_PIN, ir2Blocked ? HIGH : LOW);
  digitalWrite(FRONT_ALERT_PIN, frontBlocked ? HIGH : LOW);

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();

    if (ir1Blocked) {
      Serial.println("IR 1 notifying Due");
    }

    if (ir2Blocked) {
      Serial.println("IR 2 notifying Due");
    }

    if (frontBlocked) {
      Serial.println("Ultrasonic notifying Due");
    }

    if (rfSensor.dataReady()) {
      const bool rearBlocked = rfSensor.read(false) <= 100;
      digitalWrite(REAR_ALERT_PIN, rearBlocked ? HIGH : LOW);
      if (rearBlocked) {
        Serial.println("RF notifying Due");
      }
    }
  }
  sendHeartbeat();
  wdt_reset();
}
