#ifndef SAFETY_SYSTEM_H
#define SAFETY_SYSTEM_H

#include <Arduino.h>
#include <Ticker.h>
#include "heater_controller.h"
#include "web_interface.h"

// Hardware-based Safety System
extern Ticker safetyTimer;           // Hardware timer for safety checks
extern Ticker watchdogTimer;         // Hardware watchdog timer
extern volatile bool systemAlive;     // Watchdog heartbeat flag
extern volatile unsigned long lastSafetyCheck;  // Last safety check timestamp
extern volatile bool emergencyShutdown;     // Emergency shutdown flag

// Why the emergency shutdown happened (first cause wins; cleared by /system/reset).
// The status LED flashes orange for SHUTDOWN_TIMEOUT and yellow for the rest.
enum ShutdownReason : uint8_t {
  SHUTDOWN_NONE = 0,
  SHUTDOWN_TIMEOUT,        // Heater on longer than MAX_HEATER_TIME
  SHUTDOWN_OVER_TEMP,      // PID Temp Sensor above MAX_SAFE_TEMPERATURE
  SHUTDOWN_SENSOR,         // PID Temp Sensor fault while the heater was on
  SHUTDOWN_WATCHDOG,       // Main loop stopped feeding the watchdog
  SHUTDOWN_SAFETY_TIMER,   // Safety timer stopped running
  SHUTDOWN_MANUAL          // Emergency stop button on the web page
};
extern volatile uint8_t shutdownReason;
// When the shutdown happened and the sheet temperature then (set by
// noteEmergencyState(), called from loop())
extern unsigned long shutdownAtMs;
extern float shutdownSheetTemp;

// Stalled-loop heater cut. The safety timer turns the heater output off when
// the heater is on and no sensor sample has been taken for STALL_CUT_MS (the
// main loop is stuck in something long). The duty setting is kept, and
// restoreAfterStallCut() turns the output back on once sampling resumes, so
// the 6 h limit and the PID carry on. Only works while the stuck code still
// yields (Ticker callbacks run then); code that never yields is caught by the
// ESP8266 watchdog reset instead, which also leaves the heater off.
extern const unsigned long STALL_CUT_MS;
extern volatile bool stallCut;
extern volatile unsigned long stallCutAtMs;
extern unsigned long stallCutCount;
void restoreAfterStallCut();   // Call from loop() after sampling

extern const unsigned long SAFETY_CHECK_INTERVAL;  // Safety check every 500ms
extern const unsigned long WATCHDOG_TIMEOUT;     // 10 second watchdog timeout

// Function declarations
void IRAM_ATTR hardwareSafetyCheck();
void IRAM_ATTR watchdogCheck();
void initializeSafetySystem();
void feedWatchdog();
void emergencyShutdownSystem();
void triggerEmergencyShutdown(ShutdownReason reason);  // Sets the flag (and the reason, if first)
const char* shutdownReasonText();                      // Reason as text ("" if none)
void noteEmergencyState();   // Call from loop(): records and reports a new shutdown once

#endif // SAFETY_SYSTEM_H
