#ifndef WEB_INTERFACE_H
#define WEB_INTERFACE_H

#include <Arduino.h>
#include <ESP8266WebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include "data_manager.h"  // For SensorReading struct and buffer access
#include "sensor_manager.h"  // ADC reads and temperature conversion

// External objects
extern ESP8266WebServer server;
extern WebSocketsServer webSocket;

// External variables needed by web interface
extern unsigned long totalWebSocketMessages;
extern unsigned long connectedClients;
extern bool dataLoggingEnabled;
extern unsigned long lastSample;
extern unsigned long lastWebUpdate;

// Function declarations
void setupWebServer();
void setupWebSocket();
void sendWebUpdate();
void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length);
void servePageFile(const char* path);   // LittleFS page (path.gz if present), without stalling control

// HTTP handler functions
void handleRoot();
void handleDataDownload();
void handleDeleteAllLogs();
void handleState();
void handleEvents();
void handleEmergencyStop();
void handleStatus();
bool beginDataLogging();  // Start SD logging with current settings; false if no log file
void handleStartLogging();
void handleStopLogging();
void handleRelayOn();
void handleRelayOff();
void handleSetTemperature();
void handlePIDEnable();
void handlePIDDisable();
void handlePIDParams();
void handleHeaterStatus();
void handleListLogs();
void handleDeleteLog();
void handleSystemReset();
void handleAveraging();
void handlePIDSensor();

#endif // WEB_INTERFACE_H
