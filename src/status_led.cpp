#include "status_led.h"
#include <NeoPixelBus.h>
#include "heater_controller.h"
#include "safety_system.h"

// One pixel. The DMA method's pin is fixed to GPIO3 (RX); the constructor's
// pixel count is the only argument it uses.
static NeoPixelBus<NeoGrbFeature, NeoEsp8266Dma800KbpsMethod> statusLed(1);

// The WS2812B is very bright at full scale (and draws ~20 mA per colour from
// the USB 5 V). LED_BRIGHTNESS is the level of a full colour (0-255).
static const uint8_t LED_BRIGHTNESS = 64;
static const unsigned long LED_UPDATE_MS = 50;
static const unsigned long LED_FLASH_HALF_PERIOD_MS = 500;   // 1 Hz flashing

static bool ledReady = false;
static StatusLedStage ledStage = LED_STAGE_BOOTING;

// LED states for the serial printouts (one per meaning, not per colour step)
enum LedMode : uint8_t {
  MODE_NONE = 0, MODE_BOOTING, MODE_STARTING, MODE_IDLE, MODE_HEATER,
  MODE_FAILED, MODE_EMERGENCY_TIMEOUT, MODE_EMERGENCY_OTHER
};
static LedMode ledMode = MODE_NONE;

static const __FlashStringHelper* modeText(LedMode mode) {
  switch (mode) {
    case MODE_BOOTING:           return F("RED - booting");
    case MODE_STARTING:          return F("CYAN - preparing the web server");
    case MODE_IDLE:              return F("GREEN - ready, heater off");
    case MODE_HEATER:            return F("BLUE->RED - heater on, colour follows PWM");
    case MODE_FAILED:            return F("FLASHING RED - start-up failed");
    case MODE_EMERGENCY_TIMEOUT: return F("FLASHING ORANGE - emergency shutdown: heater timeout");
    case MODE_EMERGENCY_OTHER:   return F("FLASHING YELLOW - emergency shutdown");
    default:                     return F("off (not started)");
  }
}

// Print when the meaning changes
static void setMode(LedMode mode) {
  if (mode == ledMode) return;
  ledMode = mode;
  Serial.print(F("Status LED: "));
  Serial.println(modeText(mode));
}
static uint32_t lastColour = 0xFFFFFFFF;   // Forces the first Show()
static unsigned long lastUpdate = 0;

static uint8_t scale(uint8_t level) {
  return (uint16_t)level * LED_BRIGHTNESS / 255;
}

static void showColour(uint8_t r, uint8_t g, uint8_t b) {
  uint32_t colour = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
  if (colour == lastColour) return;   // Only send when it changes
  lastColour = colour;
  statusLed.SetPixelColor(0, RgbColor(r, g, b));
  statusLed.Show();
}

// Colour of a start-up stage (the flashing failure colour is handled in the loop)
static void showStageColour(StatusLedStage stage) {
  switch (stage) {
    case LED_STAGE_BOOTING:  showColour(scale(255), 0, 0); break;          // Red
    case LED_STAGE_STARTING: showColour(0, scale(255), scale(255)); break; // Cyan
    case LED_STAGE_READY:    showColour(0, scale(255), 0); break;          // Green
    case LED_STAGE_FAILED:   showColour(scale(255), 0, 0); break;          // Red (flashes in the loop)
  }
}

void setupStatusLed() {
  statusLed.Begin();     // Takes over GPIO3 (RX) for the I2S data output
  ledReady = true;
  Serial.println(F("Status LED: WS2812B on GPIO3 (RX), NeoPixelBus DMA"));
  setStatusLedStage(LED_STAGE_BOOTING);   // Red as soon as the LED works
}

void setStatusLedStage(StatusLedStage stage) {
  ledStage = stage;
  if (!ledReady) return;
  switch (stage) {
    case LED_STAGE_BOOTING:  setMode(MODE_BOOTING); break;
    case LED_STAGE_STARTING: setMode(MODE_STARTING); break;
    case LED_STAGE_READY:    setMode(MODE_IDLE); break;
    case LED_STAGE_FAILED:   setMode(MODE_FAILED); break;
  }
  showStageColour(stage);   // setup() blocks, so show it now rather than in the loop
}

String statusLedDescription() {
  String text = modeText(ledMode);
  if (ledMode == MODE_HEATER) {
    text += F(" (now ");
    text += String(heaterDutyCycle, 0);
    text += F("%)");
  }
  return text;
}

void statusLedLoop() {
  if (!ledReady) return;
  unsigned long now = millis();
  if (now - lastUpdate < LED_UPDATE_MS) return;
  lastUpdate = now;

  if (emergencyShutdown) {
    setMode(shutdownReason == SHUTDOWN_TIMEOUT ? MODE_EMERGENCY_TIMEOUT : MODE_EMERGENCY_OTHER);
    bool on = (now / LED_FLASH_HALF_PERIOD_MS) % 2 == 0;
    if (!on) { showColour(0, 0, 0); return; }
    if (shutdownReason == SHUTDOWN_TIMEOUT) showColour(scale(255), scale(64), 0);   // Orange
    else showColour(scale(255), scale(255), 0);                                     // Yellow
    return;
  }

  if (ledStage == LED_STAGE_FAILED) {
    setMode(MODE_FAILED);
    bool on = (now / LED_FLASH_HALF_PERIOD_MS) % 2 == 0;
    if (on) showColour(scale(255), 0, 0); else showColour(0, 0, 0);   // Flashing red
    return;
  }
  if (ledStage != LED_STAGE_READY) { showStageColour(ledStage); return; }

  bool heaterOn = pidEnabled || heaterEnabled || heaterDutyCycle > 0;
  if (!heaterOn) { setMode(MODE_IDLE); showColour(0, scale(255), 0); return; }   // Green: ready / idle
  setMode(MODE_HEATER);

  // Blue (0 %) -> red (100 %), following the PWM duty
  float duty = heaterDutyCycle;
  if (duty < 0) duty = 0;
  if (duty > 100) duty = 100;
  uint8_t red = (uint8_t)lroundf(duty * 2.55f);
  showColour(scale(red), 0, scale(255 - red));
}
