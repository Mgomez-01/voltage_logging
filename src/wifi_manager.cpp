#include "wifi_manager.h"
#include "device_config.h"

// Network name: AP_SSID_PREFIX + last 4 hex digits of the MAC (set in initializeWiFi())
char ssid[33] = AP_SSID_PREFIX "0000";
const char* password = AP_PASSWORD;

bool initializeWiFi() {
  Serial.print("Setting up WiFi Access Point... ");
  WiFi.mode(WIFI_AP);
  uint8_t mac[6];
  WiFi.softAPmacAddress(mac);
  snprintf(ssid, sizeof(ssid), "%s%02X%02X", AP_SSID_PREFIX, mac[4], mac[5]);
  bool apResult = WiFi.softAP(ssid, password);
  
  if (apResult) {
    Serial.println("OK");
    printWiFiStatus();
  } else {
    Serial.println("FAILED!");
    Serial.println("ERROR: Could not create WiFi Access Point!");
  }
  return apResult;
}

void printWiFiStatus() {
  Serial.print("SSID: ");
  Serial.println(ssid);
  Serial.print("Password: ");
  Serial.println(password);
  Serial.print("IP address: ");
  Serial.println(WiFi.softAPIP());
  Serial.print("MAC address: ");
  Serial.println(WiFi.softAPmacAddress());
}
