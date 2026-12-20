#include "web_interface.h"
#include "wifi_manager.h"
#include "sensor_manager.h"
#include "heater_controller.h"
#include "data_manager.h"
#include "safety_system.h"
#include "tuning.h"
#include "program.h"
#include "device_config.h"
#include "event_log.h"
#include "control_service.h"
#include "plot_stream.h"

// Statistics for debugging
unsigned long totalWebSocketMessages = 0;
unsigned long connectedClients = 0;

// Debug configuration for this file only (the DEBUG_* defines in main.cpp
// do not reach other .cpp files)
#define DEBUG_WEBSOCKET 0

void setupWebServer() {
  Serial.print("Setting up web server routes... ");
  server.on("/", handleRoot);
  server.on("/state", handleState);          // Everything the pages show, one JSON object
  server.on("/events", handleEvents);        // Recent events (?since=seq)
  server.on("/data.csv", handleDataDownload);
  server.on("/clear", handleDeleteAllLogs);  // Old name of /logs/delete-all (needs confirm=DELETE now)
  server.on("/status", handleStatus);
  server.on("/start", handleStartLogging);
  server.on("/stop", handleStopLogging);
  server.on("/averaging", handleAveraging);

  // Heater control routes
  server.on("/relay/on", handleRelayOn);
  server.on("/relay/off", handleRelayOff);
  server.on("/temp/set", handleSetTemperature);
  server.on("/pid/enable", handlePIDEnable);
  server.on("/pid/disable", handlePIDDisable);
  server.on("/pid/params", handlePIDParams);
  server.on("/pid/sensor", handlePIDSensor);
  server.on("/heater/status", handleHeaterStatus);

  // SD card routes
  server.on("/logs", handleListLogs);
  server.on("/logs/delete", handleDeleteLog);
  server.on("/logs/delete-all", handleDeleteAllLogs);
  
  // System control routes
  server.on("/system/reset", handleSystemReset);
  server.on("/emergency", handleEmergencyStop);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });

  // PID tuning page and tests
  setupTuningRoutes();

  // Setpoint program (experiment) page
  setupProgramRoutes();

  Serial.println("OK");
  server.begin();
  Serial.println("Web server listening on port 80");
}

void setupWebSocket() {
  Serial.print("Setting up WebSocket server... ");
  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
  // Ping every 15 s, drop a client after 2 missed pongs: a phone that went to
  // sleep is disconnected instead of making every broadcast wait for it
  webSocket.enableHeartbeat(15000, 3000, 2);
  Serial.println("OK");
  Serial.print("WebSocket server listening on port 81 at IP: ");
  Serial.println(WiFi.softAPIP());
  Serial.println("WebSocket URL should be: ws://" + WiFi.softAPIP().toString() + ":81");
}

// Temperature for JSON: null for a faulty sensor (-999) or no reading yet
static void appendTemp(String& out, float t, int decimals = 2) {
  if (isnan(t) || t < -100 || t > 400) { out += F("null"); return; }
  out += String(t, decimals);
}

// Live reading for the pages, every WEB_UPDATE_INTERVAL (main.cpp), logging or
// not. Small and fixed in shape; the slower-changing details are in /state,
// which the page fetches every few seconds and whenever "ev" (the latest event
// number) changes.
void sendWebUpdate() {
  updateDisplayReadings();   // Mean of the cycles since the last update
  connectedClients = webSocket.connectedClients();
  plotStreaming = connectedClients > 0;   // Collect plot rows only while someone watches
  if (connectedClients == 0) return;
  unsigned long startUs = micros();
  String msg;
  msg.reserve(420);
  msg += F("{\"type\":\"r\",\"up\":");  msg += millis();
  msg += F(",\"s\":");   appendTemp(msg, displaySheetTemp);
  msg += F(",\"a\":");   appendTemp(msg, displaySampleTemp);
  msg += F(",\"v\":");   msg += isnan(displaySupplyVoltage) ? String("null") : String(displaySupplyVoltage, 2);
  msg += F(",\"sp\":");  msg += String(targetTemperature, 2);
  msg += F(",\"d\":");   msg += String(heaterDutyCycle, 1);
  msg += F(",\"pid\":"); msg += pidEnabled ? 1 : 0;
  msg += F(",\"ctl\":"); msg += (int)controlSensor;
  msg += F(",\"lim\":"); msg += sheetLimited ? 1 : 0;
  msg += F(",\"low\":"); msg += supplyLow ? 1 : 0;
  msg += F(",\"log\":"); msg += dataLoggingEnabled ? 1 : 0;
  msg += F(",\"rows\":"); msg += totalReadings;
  msg += F(",\"em\":");  msg += emergencyShutdown ? 1 : 0;
  msg += F(",\"ev\":");  msg += lastEventSeq();
  appendPlotBatch(msg);      // The plot rows since the last update
  msg += '}';
  webSocket.broadcastTXT(msg);
  if (plotBatchSize()) webSocket.broadcastBIN(plotBatchData(), plotBatchSize());
  notePlotSendTime(micros() - startUs);   // Halves the rows per batch if this took too long
  totalWebSocketMessages++;
  #if DEBUG_WEBSOCKET
  if (totalWebSocketMessages % 100 == 0) {
    Serial.print("WebSocket message #"); Serial.print(totalWebSocketMessages);
    Serial.print(" to "); Serial.print(connectedClients); Serial.print(" clients: ");
    Serial.println(msg);
  }
  #endif
}

void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
  switch(type) {
    case WStype_DISCONNECTED:
      Serial.printf("WebSocket[%u] Disconnected!\n", num);
      break;
    case WStype_CONNECTED: {
      IPAddress ip = webSocket.remoteIP(num);
      Serial.printf("WebSocket[%u] Connected from %d.%d.%d.%d\n", num, ip[0], ip[1], ip[2], ip[3]);
      Serial.printf("WebSocket: Now %u clients connected\n", webSocket.connectedClients());
      JsonDocument doc;
      doc["type"] = "welcome";
      doc["device"] = DEVICE_NAME;
      doc["firmware"] = FW_VERSION;
      doc["timestamp"] = millis();
      String welcomeJson;
      serializeJson(doc, welcomeJson);
      webSocket.sendTXT(num, welcomeJson);
      Serial.println("WebSocket: Welcome message sent for sensor logger");
      break;
    }
    case WStype_TEXT:
      Serial.printf("WebSocket[%u] Received text: %s\n", num, payload);
      break;
    case WStype_ERROR:
      Serial.printf("WebSocket[%u] Error occurred\n", num);
      break;
    default:
      break;
  }
}

// ---------------------------------------------------------------------------
// Sending files without stalling the heater control
// ---------------------------------------------------------------------------
// The core's server.streamFile() sends the whole file in one call: the main
// loop (sampling, PID, safety checks) waits for all of it, which is minutes
// for a 50 MB log. This sends it a block at a time with serviceControl() in
// between, and gives up if the client stops taking data for DOWNLOAD_STALL_MS.
static const unsigned long DOWNLOAD_STALL_MS = 5000;
static const unsigned long CLIENT_WRITE_TIMEOUT_MS = 100;  // Longest single wait inside client.write()

// Returns true if the whole file was sent. `logWhileSending`: sample with
// logging (only when the file is not the log file being written).
static bool streamFileServiced(File& f, const char* contentType, bool gzipped,
                               const String& attachmentName, bool logWhileSending) {
  static uint8_t buf[1024];
  size_t size = f.size();
  if (gzipped) server.sendHeader(F("Content-Encoding"), F("gzip"));
  if (attachmentName.length()) server.sendHeader(F("Content-Disposition"), "attachment; filename=" + attachmentName);
  server.sendHeader(F("Cache-Control"), F("no-cache"));
  server.setContentLength(size);
  server.send(200, contentType, "");

  WiFiClient client = server.client();
  client.setTimeout(CLIENT_WRITE_TIMEOUT_MS);
  size_t sent = 0;
  unsigned long lastProgress = millis();
  bool ok = true;
  while (sent < size && ok) {
    int n = f.read(buf, sizeof(buf));
    if (n <= 0) { ok = false; break; }
    size_t off = 0;
    while (off < (size_t)n) {
      size_t w = client.write(buf + off, n - off);
      if (w > 0) {
        off += w;
        lastProgress = millis();
      } else if (!client.connected() || millis() - lastProgress > DOWNLOAD_STALL_MS) {
        ok = false;
        break;
      }
      if (logWhileSending) serviceControlAndLogging();
      else serviceControl();
    }
    sent += off;
    if (logWhileSending) serviceControlAndLogging();
    else serviceControl();
  }
  if (!ok) client.stop();
  return ok;
}

// Serves a page from LittleFS: path.gz (made by tools/build_web.py) if it is
// there, else the plain file
static void servePage(const char* path, const char* contentType) {
  String gzPath = String(path) + ".gz";
  bool gz = LittleFS.exists(gzPath);
  File f = LittleFS.open(gz ? gzPath : String(path), "r");
  if (!f) {
    server.send(500, "text/plain", String(F("Page not found: ")) + path +
                F(". Upload the filesystem image (pio run -t uploadfs or make filesystem)."));
    return;
  }
  streamFileServiced(f, contentType, gz, String(), true);
  f.close();
}

void servePageFile(const char* path) { servePage(path, "text/html"); }

void handleRoot() {
  servePage("/index.html", "text/html");
}

void handleDataDownload() {
  Serial.println("HTTP: Data download requested");
  if (!initializeSDCard()) {
    server.send(500, "text/plain", "SD card not found");
    return;
  }
  // No "file" argument (e.g. the main "Download Data" button): send the log
  // file currently being written. Its name changes every boot and on rotation.
  String filename = server.hasArg("file") ? server.arg("file") : String(logFileName);
  if (filename.length() == 0) {
    // Only reached if no file was given and no log file was created at boot
    server.send(404, "text/plain", "No current log file (SD card was not ready at boot)");
    return;
  }
  if (!isSafeLogName(filename.c_str())) {
    server.send(400, "text/plain", "Not a log file name");
    return;
  }
  bool current = (filename == logFileName);
  if (current) flushDataBuffer();   // Include rows still waiting in the RAM buffer
  File file = SD.open(filename, "r");
  if (!file) {
    server.send(404, "text/plain", "File not found");
    return;
  }
  Serial.print("Downloading file: ");
  Serial.println(filename);
  unsigned long skippedBefore = rowsNotLogged;
  unsigned long started = millis();
  // While the current log file is being sent, rows are sampled but not logged
  // (no writing to the file being read); other files: logging carries on
  bool ok = streamFileServiced(file, "text/csv", false, filename, !current);
  file.close();
  unsigned long skipped = rowsNotLogged - skippedBefore;
  if (!ok) {
    logEvent(PSTR("Download of %s stopped (client gone)"), filename.c_str());
  } else if (current && dataLoggingEnabled && skipped > 0) {
    logEvent(PSTR("Gap in %s: %lu rows during download"), filename.c_str(), skipped);
  }
  Serial.print("HTTP: download ");
  Serial.print(ok ? "finished" : "stopped");
  Serial.print(" in ");
  Serial.print(millis() - started);
  Serial.println(" ms");
}

// /logs/delete-all?confirm=DELETE (also /clear): deletes every log file
// except the one being written
void handleDeleteAllLogs() {
  if (server.arg("confirm") != "DELETE") {
    server.send(400, "text/plain", "Add confirm=DELETE to delete all log files");
    return;
  }
  int failed = 0;
  int removed = deleteAllLogs(&failed);
  if (removed < 0) {
    server.send(500, "text/plain", "SD card not found");
    return;
  }
  logEvent(PSTR("Deleted %d log files (kept %s)"), removed, logFileName[0] ? logFileName : "none");
  String msg = "Deleted " + String(removed) + " log files";
  if (failed) msg += ", " + String(failed) + " could not be deleted";
  if (logFileName[0]) msg += String(". Kept ") + logFileName + " (being written).";
  server.send(failed ? 500 : 200, "text/plain", msg);
}

// /status: the older full status (kept for scripts). Pages use /state.
void handleStatus() {
  // 16 conversions per sensor (~1 ms): a steadier reading than one sample
  float tempADC = readAdcChannelAveraged(THERMISTOR_CHANNEL, 16);
  float currentTemperature = convertThermistorToTemperature(tempADC);
  float auxADC = readAdcChannelAveraged(AUX_THERMISTOR_CHANNEL, 16);
  float currentAuxTemperature = convertAuxThermistorToTemperature(auxADC);
  JsonDocument doc;
  doc["timestamp"] = millis();
  doc["temperature"] = currentTemperature;            // PID Temp Sensor
  doc["auxTemperature"] = currentAuxTemperature;      // AUX Temp Sensor
  doc["adcFullScale"] = 4096;                          // MCP3208
  doc["temperatureADC"] = tempADC;
  doc["thermistorVoltage"] = thermistorAdcToVoltage(tempADC);
  doc["auxTemperatureADC"] = auxADC;
  doc["auxThermistorVoltage"] = thermistorAdcToVoltage(auxADC);
  float supplyADC = readAdcChannelAveraged(SUPPLY_CHANNEL, 16);
  doc["supplyVoltage"] = adcToSupplyVoltage(supplyADC);   // 12 V supply (V)
  doc["supplyADC"] = supplyADC;
  doc["supplyLow"] = supplyLow;
  doc["type"] = "reading";
  doc["totalReadings"] = totalReadings;
  doc["connectedClients"] = webSocket.connectedClients();
  doc["uptime"] = millis() / 1000;
  doc["loggingEnabled"] = dataLoggingEnabled;
  doc["heaterState"] = (heaterDutyCycle > 0);
  doc["heaterDutyCycle"] = heaterDutyCycle;
  doc["targetTemp"] = targetTemperature;
  doc["pidEnabled"] = pidEnabled;
  doc["pidOutput"] = pidOutput;
  doc["pidKp"] = pidKp;
  doc["pidKi"] = pidKi;
  doc["pidKd"] = pidKd;
  doc["control"] = controlSensorName(controlSensor);
  doc["sheetLimit"] = sheetLimit;
  doc["sheetLimited"] = sheetLimited;
  doc["pidFault"] = pidFaultMessage;
  doc["maxHeaterMinutes"] = MAX_HEATER_TIME / 60000UL;
  doc["averagingEnabled"] = averagingEnabled;
  doc["averageSamples"] = averageSamples;
  doc["emergencyShutdown"] = (bool)emergencyShutdown;
  doc["shutdownReason"] = shutdownReasonText();
  doc["device"] = DEVICE_NAME;
  doc["firmware"] = FW_VERSION;
  doc["built"] = FW_BUILD_DATE;
  doc["ssid"] = ssid;
  String jsonString;
  serializeJson(doc, jsonString);
  server.send(200, "application/json", jsonString);
}

static void setTemp(JsonObject o, const char* key, float t) {
  if (isnan(t) || t < -100 || t > 400) o[key] = nullptr;   // Faulty sensor (-999) or no reading yet
  else o[key] = roundf(t * 100) / 100;
}

// /state: everything the pages show, from values the firmware already has (no
// ADC reads, no SD card access). Times are millis() of the device; the page
// turns them into clock times with "up".
void handleState() {
  JsonDocument doc;
  doc["up"] = millis();
  doc["ev"] = lastEventSeq();

  JsonObject dev = doc["device"].to<JsonObject>();
  dev["name"] = DEVICE_NAME;
  dev["fw"] = FW_VERSION;
  dev["built"] = FW_BUILD_DATE;
  dev["ssid"] = ssid;
  dev["ip"] = WiFi.softAPIP().toString();
  dev["viewers"] = webSocket.connectedClients();
  dev["stations"] = WiFi.softAPgetStationNum();
  dev["heap"] = ESP.getFreeHeap();

  JsonObject t = doc["temps"].to<JsonObject>();
  setTemp(t, "sheet", displaySheetTemp);
  setTemp(t, "sample", displaySampleTemp);
  t["supply"] = isnan(displaySupplyVoltage) ? 0.0f : roundf(displaySupplyVoltage * 100) / 100;
  t["supplyLow"] = supplyLow;
  t["sheetAdc"] = isnan(displaySheetAdc) ? 0.0f : roundf(displaySheetAdc);
  t["sampleAdc"] = isnan(displaySampleAdc) ? 0.0f : roundf(displaySampleAdc);
  t["supplyAdc"] = isnan(displaySupplyAdc) ? 0.0f : roundf(displaySupplyAdc);

  JsonObject h = doc["heater"].to<JsonObject>();
  h["duty"] = roundf(heaterDutyCycle * 10) / 10;
  h["runtime"] = (heaterDutyCycle > 0) ? (millis() - heaterStartTime) / 1000 : 0;   // s of continuous heating
  h["maxMin"] = MAX_HEATER_TIME / 60000UL;
  h["manual"] = heaterDutyCycle > 0 && !pidEnabled;
  h["maxTemp"] = MAX_SAFE_TEMPERATURE;

  JsonObject pid = doc["pid"].to<JsonObject>();
  pid["on"] = pidEnabled;
  pid["target"] = targetTemperature;
  pid["kp"] = pidKp; pid["ki"] = pidKi; pid["kd"] = pidKd;
  pid["p"] = pidPTerm; pid["i"] = pidITerm; pid["d"] = pidDTerm;
  pid["out"] = pidOutput;
  pid["err"] = pidError;
  pid["ctl"] = controlSensorName(controlSensor);
  pid["limit"] = sheetLimit;
  pid["limitMin"] = MIN_SHEET_LIMIT;
  pid["limitMax"] = MAX_SHEET_LIMIT;
  pid["limited"] = sheetLimited;
  pid["fault"] = pidFaultMessage;

  JsonObject lg = doc["log"].to<JsonObject>();
  lg["on"] = dataLoggingEnabled;
  lg["file"] = logFileName;
  lg["rows"] = totalReadings;
  lg["avg"] = averagingEnabled;
  lg["avgN"] = averageSamples;
  lg["avgMin"] = MIN_AVERAGE_SAMPLES;
  lg["avgMax"] = MAX_AVERAGE_SAMPLES;
  lg["maxFileMB"] = MAX_FILE_SIZE / 1000000UL;

  JsonObject sf = doc["safety"].to<JsonObject>();
  sf["em"] = (bool)emergencyShutdown;
  sf["reason"] = shutdownReasonText();
  sf["at"] = emergencyShutdown ? shutdownAtMs : 0;
  if (emergencyShutdown) setTemp(sf, "temp", shutdownSheetTemp);
  sf["resetBelow"] = MAX_SAFE_TEMPERATURE - 10;
  sf["stallCuts"] = stallCutCount;

  JsonObject pl = doc["plot"].to<JsonObject>();   // Live plot stream (plot_stream.h)
  pl["cap"] = plotRowCap;
  pl["max"] = PLOT_MAX_ROWS;
  pl["lastMs"] = plotLastSendUs / 1000.0;
  pl["maxMs"] = plotMaxSendUs / 1000.0;
  pl["budgetMs"] = PLOT_SEND_BUDGET_US / 1000;
  pl["lost"] = plotRowsLost;
  pl["cycleMs"] = SAMPLE_INTERVAL;

  doc["program"] = programActive();
  doc["tuning"] = tuningActive();

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

// /events?since=N: events after sequence number N (all with no N)
void handleEvents() {
  uint16_t since = server.hasArg("since") ? (uint16_t)server.arg("since").toInt() : 0;
  String out;
  writeEventsJson(out, since);
  server.send(200, "application/json", out);
}

// /emergency: the page's Emergency stop button. Heater off now, latched until
// /system/reset like any other shutdown.
void handleEmergencyStop() {
  analogWrite(HEATER_PWM_PIN, 0);
  heaterDutyCycle = 0;
  heaterEnabled = false;
  pidEnabled = false;
  stopTuning("emergency stop");
  stopProgram("emergency stop");
  triggerEmergencyShutdown(SHUTDOWN_MANUAL);
  noteEmergencyState();
  server.send(200, "text/plain", "Emergency stop: heater off. Reset to use the heater again.");
}

// Start logging to the SD card with the current settings (averaging etc.).
// Retries the SD setup if no log file exists yet. Returns false if logging
// can't start (no SD card / no log file). Used by Start Logging and by the
// setpoint program.
bool beginDataLogging() {
  // If the SD card was not ready at boot, no log file was created and every
  // buffer write would fail. Try again now (e.g. after the card was inserted).
  if (logFileName[0] == '\0') {
    Serial.println("LOGGING: No log file yet - retrying SD card setup");
    initializeDataFile();
  }
  if (logFileName[0] == '\0') {
    Serial.println("LOGGING: NOT started - SD card not ready");
    return false;
  }
  if (!dataLoggingEnabled) {
    dataLoggingEnabled = true;
    lastWebUpdate = millis();
    resetRowAverage();  // Don't mix cycles from before the pause into the first averaged row
  }
  Serial.print("LOGGING: STARTED - writing to ");
  Serial.println(logFileName);
  logEvent(PSTR("Logging started: %s"), logFileName);
  return true;
}

void handleStartLogging() {
  Serial.println("HTTP: Start logging requested");
  if (!beginDataLogging()) {
    server.send(503, "text/plain", "Cannot start logging: SD card not ready (no log file). Check the card and try again.");
    return;
  }
  server.send(200, "text/plain", "Sensor logging started");
}

void handleStopLogging() {
  Serial.println("HTTP: Stop logging requested");
  stopProgram("logging stopped from the main page");
  bool was = dataLoggingEnabled;
  dataLoggingEnabled = false;
  flushDataBuffer();
  if (was) logEvent(PSTR("Logging stopped (%lu rows)"), totalReadings);
  server.send(200, "text/plain", "Sensor logging stopped");
  Serial.println("HTTP: Sensor logging STOPPED - readings paused");
}

// /averaging?enabled=0|1[&n=2..100]
// Turns averaging (oversampling) on or off. Off: every sample cycle is logged
// raw (samples = 1). On: n sample cycles are averaged into each row. Rows
// already in the buffer keep their own samples value, so nothing is flushed;
// only a partly filled average is dropped.
void handleAveraging() {
  if (!server.hasArg("enabled") && !server.hasArg("n")) {
    server.send(400, "text/plain", "Missing enabled or n parameter");
    return;
  }
  if (server.hasArg("n")) {
    long n = server.arg("n").toInt();
    if (n < MIN_AVERAGE_SAMPLES || n > MAX_AVERAGE_SAMPLES) {
      server.send(400, "text/plain", "n must be " + String(MIN_AVERAGE_SAMPLES) + "-" + String(MAX_AVERAGE_SAMPLES));
      return;
    }
    averageSamples = (uint8_t)n;
  }
  if (server.hasArg("enabled")) {
    averagingEnabled = server.arg("enabled") == "1" || server.arg("enabled") == "true";
  }
  resetRowAverage();
  if (averagingEnabled) logEvent(PSTR("Averaging on: %u cycles per row"), averageSamples);
  else logEvent(PSTR("Averaging off: raw rows"));
  String msg = averagingEnabled
      ? "Averaging ON: " + String(averageSamples) + " sample cycles per row"
      : String("Averaging OFF: every sample cycle logged raw");
  Serial.print("HTTP: ");
  Serial.println(msg);
  server.send(200, "text/plain", msg);
}

void handleRelayOn() {
  Serial.println("HTTP: Heater ON requested (manual 100% PWM)");
  stopTuning("heater turned on from the main page");
  stopProgram("heater turned on from the main page");
  heaterEnabled = true;
  pidEnabled = false;  // Disable PID for manual control
  setHeaterPower(100.0);  // Set to 100% PWM
  logEvent(PSTR("Heater on at 100%% (manual, PID off)"));
  server.send(200, "text/plain", "Heater turned ON at 100%");
}

void handleRelayOff() {
  Serial.println("HTTP: Heater OFF requested");
  stopTuning("heater turned off from the main page");
  stopProgram("heater turned off from the main page");
  bool wasOn = heaterDutyCycle > 0 || pidEnabled;
  heaterEnabled = false;
  pidEnabled = false;
  setHeaterPower(0.0);  // Set to 0% PWM
  if (wasOn) logEvent(PSTR("Heater off"));
  server.send(200, "text/plain", "Heater turned OFF");
}

void handleSetTemperature() {
  if (server.hasArg("temp")) {
    stopTuning("setpoint changed from the main page");
    stopProgram("setpoint changed from the main page");
    float newTemp = server.arg("temp").toFloat();
    if (newTemp >= 0 && newTemp <= MAX_SAFE_TEMPERATURE) {
      if (newTemp != targetTemperature) logEvent(PSTR("Setpoint %.2f -> %.2f C"), targetTemperature, newTemp);
      targetTemperature = newTemp;
      Serial.print("HTTP: Target temperature set to ");
      Serial.print(targetTemperature);
      Serial.println("°C");
      server.send(200, "text/plain", "Target temperature set to " + String(targetTemperature) + "°C");
    } else {
      server.send(400, "text/plain", "Invalid temperature (0-" + String(MAX_SAFE_TEMPERATURE) + "°C)");
    }
  } else {
    server.send(400, "text/plain", "Missing temp parameter");
  }
}

void handlePIDEnable() {
  Serial.println("HTTP: PID control ENABLED");
  stopTuning("PID enabled from the main page");
  stopProgram("PID enabled from the main page");
  pidEnabled = true;
  heaterEnabled = true;
  resetPIDState();
  lastPIDUpdate = millis() - PID_INTERVAL; // Force immediate PID update
  Serial.println("PID: Taking control of heater PWM");
  logEvent(PSTR("PID on: %s, setpoint %.2f C"), controlSensor == CONTROL_AUX_SENSOR ? "Sample" : "Sheet", targetTemperature);
  server.send(200, "text/plain", "PID control enabled - taking over heater control");
}

void handlePIDDisable() {
  Serial.println("HTTP: PID control DISABLED");
  stopTuning("PID disabled from the main page");
  stopProgram("PID disabled from the main page");
  bool was = pidEnabled;
  pidEnabled = false;
  heaterEnabled = false;
  setHeaterPower(0.0);   // Stopping the PID turns the heater off (it used to stay at the last output)
  if (was) logEvent(PSTR("PID off, heater off"));
  server.send(200, "text/plain", "PID control disabled");
}

void handlePIDParams() {
  bool updated = false;
  // The kp/ki/kd columns are written from the current gains when the buffer is
  // saved, so save the rows sampled under the old gains before changing them.
  if (server.hasArg("kp") || server.hasArg("ki") || server.hasArg("kd")) {
    stopTuning("PID gains changed");
    flushDataBuffer();
    if (bufferIndex > 0 || bufferFull) {
      Serial.println(F("WARNING: Buffer flush failed - unsaved rows will be logged with the new PID gains"));
    }
  }
  if (server.hasArg("kp")) { pidKp = server.arg("kp").toFloat(); updated = true; }
  if (server.hasArg("ki")) { pidKi = server.arg("ki").toFloat(); updated = true; }
  if (server.hasArg("kd")) { pidKd = server.arg("kd").toFloat(); updated = true; }
  if (updated) {
    Serial.print("HTTP: PID parameters updated - Kp=");
    Serial.print(pidKp);
    Serial.print(", Ki=");
    Serial.print(pidKi);
    Serial.print(", Kd=");
    Serial.println(pidKd);
    rememberActiveGains();  // These are now the selected control sensor's gains
    resetPIDState();
    logEvent(PSTR("Gains (%s): %.3f / %.4f / %.3f"), controlSensor == CONTROL_AUX_SENSOR ? "Sample" : "Sheet", pidKp, pidKi, pidKd);
    server.send(200, "text/plain", "PID parameters updated");
  } else {
    server.send(400, "text/plain", "No parameters provided");
  }
}

// /pid/sensor?s=pid|aux[&limit=120]
// Selects the sensor the PID controls, and the sheet limit used while it
// controls on AUX. Each sensor keeps its own gains; the response has the gains
// now in use so the page can show them.
void handlePIDSensor() {
  bool changeSensor = server.hasArg("s");
  ControlSensor wanted = controlSensor;
  if (changeSensor) {
    String s = server.arg("s");
    if (s == "aux") wanted = CONTROL_AUX_SENSOR;
    else if (s == "pid") wanted = CONTROL_PID_SENSOR;
    else { server.send(400, "text/plain", "s must be pid or aux"); return; }
  }
  if (server.hasArg("limit")) {
    float limit = server.arg("limit").toFloat();
    if (limit < MIN_SHEET_LIMIT || limit > MAX_SHEET_LIMIT) {
      server.send(400, "text/plain", "Sheet limit must be " + String(MIN_SHEET_LIMIT, 0) + "-" + String(MAX_SHEET_LIMIT, 0) + " C");
      return;
    }
    if (limit != sheetLimit) logEvent(PSTR("Sheet limit %.0f C"), limit);
    sheetLimit = limit;
  }
  if (changeSensor && wanted != controlSensor) {
    stopTuning("control sensor changed");
    stopProgram("control sensor changed");
    // kp/ki/kd are written from the current gains when the buffer is saved:
    // save the rows sampled under the old sensor's gains first
    flushDataBuffer();
    setControlSensor(wanted);
    logEvent(PSTR("Control on %s"), wanted == CONTROL_AUX_SENSOR ? "Sample" : "Sheet");
  }
  JsonDocument doc;
  doc["control"] = controlSensorName(controlSensor);
  doc["sheetLimit"] = sheetLimit;
  doc["kp"] = pidKp; doc["ki"] = pidKi; doc["kd"] = pidKd;
  doc["pidEnabled"] = pidEnabled;
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleHeaterStatus() {
  JsonDocument doc;
  doc["heaterEnabled"] = heaterEnabled;
  doc["heaterDutyCycle"] = heaterDutyCycle;
  doc["heaterState"] = (heaterDutyCycle > 0);
  doc["targetTemp"] = targetTemperature;
  doc["pidEnabled"] = pidEnabled;
  doc["pidOutput"] = pidOutput;
  doc["pidError"] = pidError;
  doc["pidKp"] = pidKp;
  doc["pidKi"] = pidKi;
  doc["pidKd"] = pidKd;
  doc["control"] = controlSensorName(controlSensor);
  doc["sheetLimit"] = sheetLimit;
  doc["sheetLimited"] = sheetLimited;
  doc["pidFault"] = pidFaultMessage;
  doc["heaterRuntime"] = (heaterDutyCycle > 0) ? (millis() - heaterStartTime) / 1000 : 0;
  String jsonString;
  serializeJson(doc, jsonString);
  server.send(200, "application/json", jsonString);
}

// /logs: {"sd":true,"current":"data_3.log","files":[{"name":..,"size":..},...]}
void handleListLogs() {
  if (!initializeSDCard()) {
    server.send(200, "application/json", F("{\"sd\":false,\"current\":\"\",\"files\":[]}"));
    return;
  }
  JsonDocument doc;
  doc["sd"] = true;
  doc["current"] = logFileName;
  JsonArray logs = doc["files"].to<JsonArray>();
  File root = SD.open("/");
  int n = 0;
  while (root && n < 200) {
    File entry = root.openNextFile();
    if (!entry) break;
    if (!entry.isDirectory() && isSafeLogName(entry.name())) {
      JsonObject log = logs.add<JsonObject>();
      log["name"] = entry.name();
      log["size"] = entry.size();
      n++;
    }
    entry.close();
    serviceControl();
  }
  if (root) root.close();
  String jsonString;
  serializeJson(doc, jsonString);
  server.send(200, "application/json", jsonString);
}

// /logs/delete?file=data_2.log. The file being written can't be deleted.
void handleDeleteLog() {
  if (!server.hasArg("file")) {
    server.send(400, "text/plain", "Missing file parameter");
    return;
  }
  String filename = server.arg("file");
  if (!isSafeLogName(filename.c_str())) {
    server.send(400, "text/plain", "Not a log file name");
    return;
  }
  if (filename == logFileName) {
    server.send(409, "text/plain", "That file is being written and can't be deleted");
    return;
  }
  if (!initializeSDCard()) {
    server.send(500, "text/plain", "SD card not found");
    return;
  }
  if (SD.remove(filename)) {
    logEvent(PSTR("Deleted %s"), filename.c_str());
    server.send(200, "text/plain", "Deleted " + filename);
  } else {
    server.send(500, "text/plain", "Could not delete " + filename);
  }
}

void handleSystemReset() {
  Serial.println("HTTP: System reset requested");
  if (!emergencyShutdown) {
    server.send(200, "text/plain", "No emergency shutdown to clear");
    return;
  }
  stopTuning("system reset");
  stopProgram("system reset");
  
  // Safety check - verify temperature is reasonable before allowing reset
  float currentTemp = convertThermistorToTemperature(readAdcChannelAveraged(THERMISTOR_CHANNEL, 16));
  
  // Don't allow reset if temperature is dangerously high
  if (currentTemp > MAX_SAFE_TEMPERATURE - 10) {
    Serial.print("RESET DENIED: Temperature too high (");
    Serial.print(currentTemp);
    Serial.println("°C)");
    server.send(403, "text/plain", "Can't reset yet: the sheet is " + String(currentTemp, 1) +
                " C. Wait until it is below " + String(MAX_SAFE_TEMPERATURE - 10, 0) + " C.");
    return;
  }
  
  // Check if temperature sensor is working
  if (isnan(currentTemp) || currentTemp < -50 || currentTemp > 200) {
    Serial.println("RESET DENIED: Temperature sensor not reading properly");
    server.send(403, "text/plain", "Can't reset: the sheet sensor is not reading. Check its connection (J4).");
    return;
  }
  
  Serial.println("RESET: Safety checks passed, clearing emergency state");
  Serial.print("RESET: Current temperature: ");
  Serial.print(currentTemp);
  Serial.println("°C (safe)");
  
  // CRITICAL: Clear the data buffer FIRST to remove stale temperature readings
  // This prevents old high-temp readings from triggering another emergency
  // Do this BEFORE clearing emergency flag to prevent race condition
  bufferIndex = 0;
  bufferFull = false;
  Serial.println("RESET: Data buffer cleared (removed stale readings)");
  // Sampling stops during the shutdown, so the live reading is the one from
  // before it (maybe the over-temperature itself). Replace it with this read.
  livePidTemperature = currentTemp;
  liveSampleTime = millis() ? millis() : 1;
  
  // Small delay to ensure any in-flight safety checks see the cleared buffer
  delay(10);
  
  // Clear emergency shutdown flag (safe now that buffer is cleared)
  emergencyShutdown = false;
  shutdownReason = SHUTDOWN_NONE;
  Serial.println("RESET: Emergency shutdown flag cleared");
  
  // Reset heater state
  heaterEnabled = false;
  pidEnabled = false;
  setHeaterPower(0.0);
  
  // Reset PID state
  resetPIDState();
  pidOutput = 0;
  
  // Reset safety system state
  systemAlive = true;
  
  // Reset emergency cleanup flag (in safety_system.cpp)
  // This is handled by clearing emergencyShutdown flag which resets the static in emergencyShutdownSystem()
  
  // Keep data logging paused (user must manually restart)
  dataLoggingEnabled = false;
  
  Serial.println("RESET: System state cleared");
  Serial.println("RESET: All heater control disabled");
  Serial.println("RESET: Data logging paused");
  Serial.println("RESET: System ready for normal operation");
  Serial.println("RESET: User must manually re-enable desired features");
  
  stallCut = false;
  logEvent(PSTR("Emergency cleared (sheet %.1f C)"), currentTemp);
  server.send(200, "text/plain", "Emergency state cleared. Sheet " + String(currentTemp, 1) + " C. Heater and PID are off.");
}
