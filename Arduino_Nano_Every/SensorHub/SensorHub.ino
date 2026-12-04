#include <Wire.h>
#include <VL53L1X.h>
#include <avr/wdt.h>

// IR Sensors
const int IR_PIN_1 = 12;
const int IR_1_INT = 2;

const int IR_PIN_2 = 14;
const int IR_2_INT = 3;

// Ultrasonic Sensor
const int US_TRIG_PIN = 7;
const int US_ECHO_PIN = 8;
const unsigned long US_TIMEOUT_US = 50000;
const unsigned long US_INTERVAL_US = 60000;
const int US_INT = 4;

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
const int RF_INT = 5;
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

// Interrupts
unsigned long pulseStart[4] = {0};
bool pulseActive[4] = {false};
const unsigned long PULSE_WIDTH_US = 100;

const int interruptPins[4] = { IR_1_INT, IR_2_INT, US_INT, RF_INT};

void notifyDue(int index) {
  digitalWrite(interruptPins[index], HIGH);
  pulseStart[index] = micros();
  pulseActive[index] = true;
}

void updateNotifications() {
  unsigned long now = micros();

  for (int i = 0; i < 4; i++) {
    if (pulseActive[i] && now - pulseStart[i] >= PULSE_WIDTH_US) {
      digitalWrite(interruptPins[i], LOW);
      pulseActive[i] = false;
    }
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

void updates(){
  updateUltrasonic();
  updateNotifications();
}

void setup() {
  Serial.begin(9600); // Initialize serial monitor
  wdt_enable(WDT_PERIOD_2KCLK_gc);

  // Initialize heartbeat
  pinMode(HEARTBEAT_OUT_PIN, OUTPUT);
  digitalWrite(HEARTBEAT_OUT_PIN, LOW);

  // IR Sensors (Digital Pins)
  pinMode(IR_PIN_1, INPUT); // IR #1 Out
  pinMode(IR_1_INT, OUTPUT); // IR #1 Interrupt
  digitalWrite(IR_1_INT, LOW);

  pinMode(IR_PIN_2, INPUT); // IR #2 Out
  pinMode(IR_2_INT, OUTPUT); // IR #2 Interrupt
  digitalWrite(IR_2_INT, LOW);

  // Ultrasonic Sensor
  pinMode(US_TRIG_PIN, OUTPUT);
  pinMode(US_ECHO_PIN, INPUT);
  digitalWrite(US_TRIG_PIN, LOW);

  pinMode(US_INT, OUTPUT);
  digitalWrite(US_INT, LOW);

  attachInterrupt(digitalPinToInterrupt(US_ECHO_PIN), ultrasonicISR, CHANGE);

  // Rangefinder Sensor
  Wire.begin();
  Wire.setClock(400000); // use 400 kHz I2C
  pinMode(RF_INT, OUTPUT);
  digitalWrite(RF_INT, LOW);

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
  updates();
  
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    // Read the state of IR pins
    int ir1State = digitalRead(IR_PIN_1);
    int ir2State = digitalRead(IR_PIN_2);

    //Serial.print("IR 1 State: ");
    //Serial.println(ir1State);
    if (ir1State == 0){
      Serial.println("IR 1 notifying Due");
      notifyDue(0);
    }

    //Serial.print("IR 2 State: ");
    //Serial.println(ir2State);
    if (ir2State == 0){
      Serial.println("IR 2 notifying Due");
      notifyDue(1);
    }

    //Serial.print("Ultrasonic Distance: "); 
    //Serial.println(ultrasonicDistance);
    if (ultrasonicDistance <= 40){
      Serial.println("Ultrasonic notifying Due");
      notifyDue(2);
    }

    if (rfSensor.dataReady()) {
      uint16_t rfDistance = rfSensor.read(false);
      //Serial.print("RF Distance: ");
      //Serial.println(rfDistance);
      if (rfDistance <= 100){
        Serial.println("RF notifying Due");
        notifyDue(3);
      }
    }
  }
  sendHeartbeat();
  wdt_reset();
}
