#include "safety_system.h"
#include "sensor_manager.h"
#include "event_log.h"

// Hardware-based Safety System
Ticker safetyTimer;           // Hardware timer for safety checks
Ticker watchdogTimer;         // Hardware watchdog timer
volatile bool systemAlive = true;     // Watchdog heartbeat flag
volatile unsigned long lastSafetyCheck = 0;  // Last safety check timestamp
volatile bool emergencyShutdown = false;     // Emergency shutdown flag
volatile uint8_t shutdownReason = SHUTDOWN_NONE;
const unsigned long SAFETY_CHECK_INTERVAL = 500;  // Safety check every 500ms
const unsigned long WATCHDOG_TIMEOUT = 10000;     // 10 second watchdog timeout
unsigned long shutdownAtMs = 0;
float shutdownSheetTemp = NAN;
const unsigned long STALL_CUT_MS = 2000;
volatile bool stallCut = false;
volatile unsigned long stallCutAtMs = 0;
unsigned long stallCutCount = 0;

void IRAM_ATTR hardwareSafetyCheck() {
  lastSafetyCheck = millis();
  if (heaterDutyCycle > 0 && millis() - heaterStartTime > MAX_HEATER_TIME) {
    analogWrite(HEATER_PWM_PIN, 0);  // Turn off PWM
    heaterDutyCycle = 0.0;
    heaterEnabled = false;
    pidEnabled = false;
    if (!emergencyShutdown) shutdownReason = SHUTDOWN_TIMEOUT;
    emergencyShutdown = true;
  }
  // Stalled-loop cut (see safety_system.h): no sample for STALL_CUT_MS while heating
  unsigned long sampleAt = liveSampleTime;
  if (!stallCut && heaterDutyCycle > 0 && sampleAt != 0 && millis() - sampleAt > STALL_CUT_MS) {
    analogWrite(HEATER_PWM_PIN, 0);
    stallCutAtMs = millis();
    stallCut = true;
  }
}

void restoreAfterStallCut() {
  if (!stallCut) return;
  if (liveSampleTime == 0 || millis() - liveSampleTime > 100) return;   // Still no fresh sample
  unsigned long pausedMs = millis() - stallCutAtMs;
  stallCut = false;
  stallCutCount++;
  if (!emergencyShutdown && heaterDutyCycle > 0) {
    analogWrite(HEATER_PWM_PIN, (int)((heaterDutyCycle / 100.0) * PWM_RANGE));
  }
  logEvent(PSTR("Heater paused %lu ms: control loop stalled"), pausedMs);
}

void IRAM_ATTR watchdogCheck() {
  if (!systemAlive && !emergencyShutdown) { // Only trigger if not already shut down
    Serial.println("!!! WATCHDOG STARVED - EMERGENCY SHUTDOWN !!!");
    Serial.println("!!! Forcing immediate file cleanup !!!");
    analogWrite(HEATER_PWM_PIN, 0);  // Turn off PWM
    shutdownReason = SHUTDOWN_WATCHDOG;
    emergencyShutdown = true;
    // Don't rely on hardware WDT, manage via flag
  }
  systemAlive = false;
}

void initializeSafetySystem() {
  // We will manage our own watchdog, but keep ESP WDT as a final backup
  ESP.wdtEnable(WATCHDOG_TIMEOUT);
  safetyTimer.attach_ms(SAFETY_CHECK_INTERVAL, hardwareSafetyCheck);
  watchdogTimer.attach_ms(8000, watchdogCheck); // Check every 8 seconds (allows time for file operations)
  systemAlive = true;
  emergencyShutdown = false;
  shutdownReason = SHUTDOWN_NONE;
  lastSafetyCheck = millis();
}

void triggerEmergencyShutdown(ShutdownReason reason) {
  if (!emergencyShutdown) shutdownReason = reason;
  emergencyShutdown = true;
}

const char* shutdownReasonText() {
  switch (shutdownReason) {
    case SHUTDOWN_TIMEOUT:      return "heater timeout";
    case SHUTDOWN_OVER_TEMP:    return "over-temperature";
    case SHUTDOWN_SENSOR:       return "temperature sensor fault";
    case SHUTDOWN_WATCHDOG:     return "watchdog";
    case SHUTDOWN_SAFETY_TIMER: return "safety timer stopped";
    case SHUTDOWN_MANUAL:       return "emergency stop button";
    default:                    return emergencyShutdown ? "unknown" : "";
  }
}

void noteEmergencyState() {
  static bool seen = false;
  if (!emergencyShutdown) { seen = false; return; }
  if (seen) return;
  seen = true;
  shutdownAtMs = millis();
  shutdownSheetTemp = livePidTemperature;
  if (isnan(shutdownSheetTemp) || shutdownSheetTemp < -50 || shutdownSheetTemp > 300)
    logEvent(PSTR("EMERGENCY SHUTDOWN: %s"), shutdownReasonText());
  else
    logEvent(PSTR("EMERGENCY SHUTDOWN: %s (sheet %.1f C)"), shutdownReasonText(), shutdownSheetTemp);
}

void feedWatchdog() {
  systemAlive = true;
  ESP.wdtFeed();
}

void emergencyShutdownSystem() {
  static unsigned long lastShutdownMessage = 0;
  static bool cleanupDone = false;
  
  // Reset cleanup flag if no longer in emergency (allows re-entry)
  if (!emergencyShutdown) {
    cleanupDone = false;
  }
  
  // Perform cleanup once per emergency event
  if (!cleanupDone && emergencyShutdown) {
    emergencyFileCleanup();  // Close any open files
    cleanupDone = true;
  }
  
  analogWrite(HEATER_PWM_PIN, 0);  // Turn off PWM
  heaterDutyCycle = 0.0;
  heaterEnabled = false;
  pidEnabled = false;
  dataLoggingEnabled = false; // Stop logging
  
  if (millis() - lastShutdownMessage > 5000) {
    Serial.println("*** EMERGENCY SHUTDOWN ACTIVE ***");
    Serial.println("*** HEATER DISABLED - SYSTEM SAFE ***");
    Serial.println("*** Use 'System Reset' button in web interface to recover ***");
    Serial.println("*** Or send GET request to /system/reset ***");
    lastShutdownMessage = millis();
  }
  server.handleClient(); // Keep server responsive for reset button
  webSocket.loop();      // Keep WebSocket responsive
  delay(10); // Prevent tight loop in shutdown
}
