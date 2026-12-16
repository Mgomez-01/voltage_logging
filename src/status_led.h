#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <Arduino.h>

// WS2812B status LED (D2 on the PCB), data on RX / GPIO3 through a
// 74AHCT1G125 level shifter (U3). Driven by NeoPixelBus with the ESP8266 DMA
// (I2S) method, which only works on GPIO3 and does not block interrupts, so the
// heater PWM and WiFi are not disturbed. Serial must be TX-only (main.cpp).
//
// Start-up (set from setup() in main.cpp):
//   Red                    booting: LED, heater output and ADC being set up
//   Cyan                   preparing the web server: flash file system, WiFi
//                          access point, web pages, WebSocket, SD card, safety system
//   Green                  ready: connect to the WiFi network and open the page
//   Flashing red           start-up failed (flash file system or WiFi access
//                          point); see the serial output
//
// After start-up:
//   Green                  idle, heater off (no PID, no manual power)
//   Blue -> red            heater on: colour follows the PWM duty, blue = 0 %, red = 100 %
//   Flashing orange        emergency shutdown because the heater ran longer than MAX_HEATER_TIME
//   Flashing yellow        any other emergency shutdown (over-temperature, sensor fault, watchdog)

enum StatusLedStage : uint8_t {
  LED_STAGE_BOOTING = 0,   // Red
  LED_STAGE_STARTING,      // Cyan
  LED_STAGE_READY,         // Green when idle; heater / emergency colours from here on
  LED_STAGE_FAILED         // Flashing red
};

void setupStatusLed();   // Call after Serial.begin(); turns the LED red (booting)
void setStatusLedStage(StatusLedStage stage);  // Shows the stage's colour straight away
void statusLedLoop();    // Call from loop(); updates at most every 50 ms, sends only on change
// What the LED is showing, e.g. "GREEN - ready, heater off" (for the serial
// debug summary). Every change of state is also printed when it happens
// (not each step of the heater colour).
String statusLedDescription();

#endif // STATUS_LED_H
