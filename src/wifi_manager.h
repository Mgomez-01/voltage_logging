#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <WebSocketsServer.h>

// External objects that will be defined elsewhere
extern ESP8266WebServer server;
extern WebSocketsServer webSocket;

// WiFi configuration
extern char ssid[33];          // AP_SSID_PREFIX + last 4 hex of the MAC (device_config.h)
extern const char* password;

// Function declarations
bool initializeWiFi();   // false if the access point could not be started
void printWiFiStatus();

#endif // WIFI_MANAGER_H
