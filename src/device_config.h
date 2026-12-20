#ifndef DEVICE_CONFIG_H
#define DEVICE_CONFIG_H

// Device identity and Wi-Fi settings: the one place to change them.

// Firmware version, shown in the page header and footer and in /status and /state.
// Bump it whenever a build goes onto boards other people use.
#define FW_VERSION "1.0.0"
#define FW_BUILD_DATE __DATE__ " " __TIME__   // Time this file was compiled

// Name in the page footer, /status and /state, and in the boot message. (The
// title at the top of the pages is set in web/common.js, HEADER_HTML.)
#define DEVICE_NAME "Heater Controller"

// Wi-Fi access point. The network name is AP_SSID_PREFIX plus the last 4 hex
// digits of the board's MAC address (e.g. "HeaterCtl-3F2A"), so several boards
// in one room each get their own network. The same suffix is printed on the
// serial port at boot and shown on the page's Diagnostics card.
#define AP_SSID_PREFIX "HeaterCtl-"

// =====================================================================
// CHANGE THIS PASSWORD BEFORE GIVING BOARDS TO THE GROUP.
// It is the old default, kept so existing users can still connect. Anyone
// who can join the network can turn the heater on. WPA2 needs 8-63
// characters. All boards built from this file share it.
// =====================================================================
#define AP_PASSWORD "voltage123"

#endif // DEVICE_CONFIG_H
