#ifndef EVENT_LOG_H
#define EVENT_LOG_H

#include <Arduino.h>

// Short list of recent events (logging started, setpoint changed, emergency
// shutdown, ...) shown in the Events card of the web page. Kept in RAM only:
// EVENT_LOG_SIZE entries of up to EVENT_TEXT_LEN - 1 characters, the oldest
// dropped first. Every event is also printed on the serial port.
//
// Each event gets a sequence number. The page fetches /events?since=N when the
// number in the WebSocket update changes.

static const uint8_t EVENT_LOG_SIZE = 16;
static const uint8_t EVENT_TEXT_LEN = 60;

// printf-style; the format must be in flash: logEvent(PSTR("Setpoint %.1f C"), t)
void logEvent(PGM_P format, ...);
uint16_t lastEventSeq();                        // 0 = no events yet
void writeEventsJson(String& out, uint16_t since);  // {"seq":N,"now":ms,"ev":[[seq,ms,"text"],...]}

#endif // EVENT_LOG_H
