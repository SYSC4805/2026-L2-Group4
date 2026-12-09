#include "BatteryHandler.h"
#include "Config.h"

static constexpr bool BATTERY_MONITOR_ENABLED = false;

// Configure the battery voltage pin as an input
void batteryBegin() {
  pinMode(BATTERY_PIN, INPUT);
}

// Get battery voltage using voltage divider and ADC
float batteryVoltage() {
  int raw = analogRead(BATTERY_PIN);
  float adcVoltage = (raw / ADC_MAX) * ADC_REF_V;
  float dividerRatio = (BATTERY_R_TOP + BATTERY_R_BOTTOM) / BATTERY_R_BOTTOM;

  return adcVoltage * dividerRatio;
}

// Check if battery voltage is below the low threshold but above the critical threshold
bool batteryIsLow() {
  if (!BATTERY_MONITOR_ENABLED) {
    return false;
  }

  float voltage = batteryVoltage();
  return voltage <= LOW_BATTERY_V && voltage > CRITICAL_BATTERY_V;
}

// Check if battery voltage is below the critical threshold
bool batteryIsCritical() {
  return BATTERY_MONITOR_ENABLED && batteryVoltage() <= CRITICAL_BATTERY_V;
}
